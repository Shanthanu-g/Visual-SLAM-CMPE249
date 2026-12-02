"""
Offline analysis of CARLA GT-vs-SLAM run bundles.

Owner: Bhavdeep. Consumes the telemetry contract in
docs/experiment_protocol.md. Has no dependency on CARLA or ORB-SLAM3, so
it runs on any machine with exported run directories.

Entry points
------------
analyze_pair(pair_dir)            -> (dict, trials)  (one GT/SLAM pair)
write_pair_report(pair_dir)       -> dict   (writes evaluation/comparison.json/.md/.png)
aggregate(results_root)           -> DataFrame (all pairs, per trial)
write_aggregate_report(root, out) -> DataFrame

report.report(output_directory) adds this evaluation without replacing raw runner reports.
"""
from __future__ import annotations

import json
import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

ARMS = ("ground_truth", "orb_slam3")

REQUIRED_COLUMNS = [
    "frame", "time_s",
    "gt_x", "gt_y", "gt_yaw_rad",
    "est_x", "est_y", "est_yaw_rad",
    "position_error_m", "heading_error_deg",
    "cross_track_m", "completion", "speed_mps",
    "steer", "throttle", "brake",
    "tracking_state", "map_id", "localization_valid", "map_reset",
    "tracking_ms", "roundtrip_ms",
    "lane_departure", "collision_count", "lane_invasion_count",
]
# Without these, the trial cannot be scored at all -> infrastructure_error.
CRITICAL_COLUMNS = ["time_s", "gt_x", "gt_y", "cross_track_m", "completion"]

# Error-burst and route thresholds used by the offline reports.
DEFAULT_THRESHOLDS = {
    "burst_position_m": 1.0,
    "burst_heading_deg": 5.0,
    "burst_min_duration_s": 0.25,
    "burst_response_window_s": 2.0,
    "completion_threshold": 0.98,
}

EXPECTED_TRIAL_FILES = [
    "telemetry.csv", "summary.json", "initial_anchor.json", "physics.json",
    "stereo.yaml", "orb.log", "drive.mp4",
]


# --------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------
@dataclass
class Trial:
    arm: str
    path: Path
    df: pd.DataFrame | None = None
    summary: dict = field(default_factory=dict)
    issues: list[str] = field(default_factory=list)
    missing_files: list[str] = field(default_factory=list)
    scorable: bool = False
    policy: dict = field(default_factory=dict)


def _read_json(path: Path, issues: list[str]) -> dict:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text())
    except (json.JSONDecodeError, OSError) as e:
        issues.append(f"{path.name} unreadable: {e}")
        return {}


def load_trial(trial_dir: Path, arm: str) -> Trial:
    t = Trial(arm=arm, path=trial_dir)
    if not trial_dir.is_dir():
        t.issues.append(f"trial directory missing: {trial_dir.name}/")
        t.missing_files = list(EXPECTED_TRIAL_FILES)
        return t

    t.missing_files = [f for f in EXPECTED_TRIAL_FILES if not (trial_dir / f).exists()]
    t.summary = _read_json(trial_dir / "summary.json", t.issues)

    tel = trial_dir / "telemetry.csv"
    if not tel.exists():
        t.issues.append("telemetry.csv missing")
        return t
    try:
        df = pd.read_csv(tel)
    except (pd.errors.EmptyDataError, pd.errors.ParserError, UnicodeDecodeError) as e:
        t.issues.append(f"telemetry.csv unreadable: {type(e).__name__}")
        return t

    missing_cols = [c for c in REQUIRED_COLUMNS if c not in df.columns]
    if missing_cols:
        t.issues.append(f"telemetry missing columns: {', '.join(missing_cols)}")
        t.issues.append("telemetry contract incomplete; trial not scorable")
        return t
    if len(df) == 0:
        t.issues.append("telemetry.csv has no rows")
        return t

    # Coerce numerics; record (don't hide) non-numeric junk.
    for c in df.columns:
        if c in REQUIRED_COLUMNS:
            before = df[c].isna().sum()
            df[c] = pd.to_numeric(df[c], errors="coerce")
            bad = int(df[c].isna().sum() - before)
            if bad:
                t.issues.append(f"{bad} non-numeric value(s) in '{c}'")

    if not np.isfinite(df[CRITICAL_COLUMNS].to_numpy(dtype=float)).all():
        t.issues.append("critical telemetry contains non-finite/non-numeric values")
        return t
    if (np.diff(df['time_s']) <= 0).any() or (np.diff(df['frame']) <= 0).any():
        t.issues.append("time_s/frame must increase strictly; telemetry is not reordered")
        return t
    valid = df['localization_valid'] == 1
    if not np.isfinite(df.loc[valid, ['est_x', 'est_y', 'est_yaw_rad', 'position_error_m', 'heading_error_deg']].to_numpy(dtype=float)).all():
        t.issues.append("valid pose contains non-finite estimates/errors")
        return t
    df = df.reset_index(drop=True)
    t.df = df
    t.scorable = True
    return t


def load_pair(pair_dir: Path) -> tuple[dict, dict[str, Trial], list[str]]:
    pair_dir = Path(pair_dir)
    issues: list[str] = []
    manifest = _read_json(pair_dir / "manifest.json", issues)
    if not (pair_dir / "manifest.json").exists():
        issues.append("manifest.json missing: scenario/repetition unknown")
    metadata = _read_json(pair_dir / 'evaluation_metadata.json', issues)
    if metadata:
        expected = hashlib.sha256((pair_dir / 'manifest.json').read_bytes()).hexdigest()
        if metadata.get('source_manifest_sha256') != expected:
            issues.append('evaluation metadata does not match source manifest; metadata ignored')
        else:
            for key in ['run_id', 'condition_id', 'repetition', 'seed', 'kind']:
                if key in metadata:
                    if key in manifest and manifest[key] != metadata[key]:
                        issues.append(f'evaluation metadata conflicts with manifest: {key}')
                    else:
                        manifest[key] = metadata[key]
    aliases = {'baseline': 'baseline_day', 'higher_speed': 'high_speed'}
    scenario_id = manifest.get('scenario', {}).get('id')
    if scenario_id and not manifest.get('condition_id'):
        manifest['condition_id'] = aliases.get(scenario_id, scenario_id)
    if manifest.get('seed') is None:
        manifest['seed'] = manifest.get('config', {}).get('seed')
    trials = {arm: load_trial(pair_dir / arm, arm) for arm in ARMS}
    for trial in trials.values():
        trial.policy = manifest.get('config', {})
        if trial.policy.get('record_video') is False and 'drive.mp4' in trial.missing_files:
            trial.missing_files.remove('drive.mp4')
    return manifest, trials, issues


# --------------------------------------------------------------------------
# Metrics
# --------------------------------------------------------------------------
def _f(x: Any) -> float | None:
    """JSON-safe float (NaN/inf -> None)."""
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    # Preserve measured precision; round only when formatting the presentation.
    return None if (math.isnan(x) or math.isinf(x)) else x


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """Inclusive (start, end) index ranges where mask is True."""
    out, start = [], None
    for i, v in enumerate(mask):
        if v and start is None:
            start = i
        elif not v and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


def _dt(df: pd.DataFrame) -> float:
    d = np.diff(df["time_s"].to_numpy())
    d = d[d > 0]
    return float(np.median(d)) if len(d) else 0.05


def _span_s(df, a, b, dt) -> float:
    t = df["time_s"].to_numpy()
    return float(t[b] - t[a] + dt)


def driving_metrics(df: pd.DataFrame, policy=None) -> dict:
    ct = df["cross_track_m"].dropna().abs()
    m = {
        "completion": _f(df["completion"].max()),
        "duration_s": _f(df["time_s"].max() - df["time_s"].min()),
        "cross_track_rmse_m": _f(np.sqrt((ct ** 2).mean())) if len(ct) else None,
        "cross_track_p95_m": _f(ct.quantile(0.95)) if len(ct) else None,
        "cross_track_max_m": _f(ct.max()) if len(ct) else None,
    }
    for c, key in [("collision_count", "collisions"), ("lane_invasion_count", "lane_invasions")]:
        m[key] = int(df[c].max()) if c in df and df[c].notna().any() else None
    flags = (df['lane_departure'] > 0).to_numpy()
    m['lane_boundary_exceeded'] = bool(flags.any())
    duration = (policy or {}).get('lane_departure_duration_s', 0.)
    m['lane_departure'] = any(_span_s(df, a, b, _dt(df)) + 1e-7 >= duration for a, b in _runs(flags))
    return m


def localization_metrics(df: pd.DataFrame) -> dict:
    if "localization_valid" not in df:
        return {"available": False}
    valid = (df["localization_valid"] == 1).to_numpy()
    dt = _dt(df)
    m: dict[str, Any] = {"available": True,
                         "valid_pose_fraction": _f(valid.mean()) if len(valid) else None}
    v = df.loc[valid]
    pe = v["position_error_m"].dropna() if "position_error_m" in v else pd.Series(dtype=float)
    he = v["heading_error_deg"].dropna().abs() if "heading_error_deg" in v else pd.Series(dtype=float)
    # Invalid frames are excluded, never zero-filled. No valid frames -> undefined (None).
    m.update({
        "position_error_mean_m": _f(pe.mean()) if len(pe) else None,
        "position_error_rmse_m": _f(np.sqrt((pe ** 2).mean())) if len(pe) else None,
        "position_error_p95_m": _f(pe.quantile(0.95)) if len(pe) else None,
        "position_error_max_m": _f(pe.max()) if len(pe) else None,
        "heading_error_mean_deg": _f(he.mean()) if len(he) else None,
        "heading_error_p95_deg": _f(he.quantile(0.95)) if len(he) else None,
        "heading_error_max_deg": _f(he.max()) if len(he) else None,
    })
    # Tracking loss: invalid runs after the first valid frame (initialization excluded).
    first_valid = int(np.argmax(valid)) if valid.any() else len(valid)
    losses = [(a, b) for a, b in _runs(~valid) if a >= first_valid]
    durs = [_span_s(df, a, b, dt) for a, b in losses]
    m.update({
        "tracking_loss_episodes": len(losses),
        "tracking_loss_total_s": _f(sum(durs)) if durs else 0.0,
        "tracking_loss_longest_s": _f(max(durs)) if durs else 0.0,
        "initialization_s": _f(_span_s(df, 0, first_valid - 1, dt)) if first_valid > 0 and valid.any() else (0.0 if valid.any() else None),
        "map_resets": int(((df['map_reset'] == 1) & ((df['map_reset'].shift(fill_value=0) != 1) | (df['map_id'].diff().fillna(0) != 0))).sum()) if 'map_reset' in df else None,
    })
    return m


def timing_metrics(df: pd.DataFrame) -> dict:
    out = {}
    for c in ("tracking_ms", "roundtrip_ms"):
        s = df[c].dropna() if c in df else pd.Series(dtype=float)
        out[f"{c}_mean"] = _f(s.mean()) if len(s) else None
        out[f"{c}_p95"] = _f(s.quantile(0.95)) if len(s) else None
        out[f"{c}_max"] = _f(s.max()) if len(s) else None
    out["note"] = "wall-clock; not injected as control delay"
    return out


def find_error_bursts(df: pd.DataFrame, th: dict = DEFAULT_THRESHOLDS) -> list[dict]:
    if "localization_valid" not in df:
        return []
    valid = (df["localization_valid"] == 1).to_numpy()
    pe = df["position_error_m"].fillna(0).to_numpy()
    he = df["heading_error_deg"].fillna(0).abs().to_numpy()
    over_p = valid & (pe > th["burst_position_m"])
    over_h = valid & (he > th["burst_heading_deg"])
    dt = _dt(df)
    t = df["time_s"].to_numpy()
    bursts = []
    for a, b in _runs(over_p | over_h):
        dur = _span_s(df, a, b, dt)
        if dur < th["burst_min_duration_s"]:
            continue
        p_hit, h_hit = over_p[a:b + 1].any(), over_h[a:b + 1].any()
        # Response window: from burst start through window_s after burst end.
        win = (t >= t[a]) & (t <= t[b] + th["burst_response_window_s"])
        w = df.loc[win]
        dsteer = w["steer"].diff().abs().max() if "steer" in w and len(w) > 1 else None
        term = False
        if "collision_count" in df:
            term |= bool(w["collision_count"].max() > df["collision_count"].iloc[a])
        if "lane_departure" in df:
            term |= bool((w["lane_departure"] > 0).any())
        bursts.append({
            "start_s": _f(t[a]), "end_s": _f(t[b]), "duration_s": _f(dur),
            "trigger": "both" if (p_hit and h_hit) else ("position" if p_hit else "heading"),
            "peak_position_error_m": _f(pe[a:b + 1].max()),
            "peak_heading_error_deg": _f(he[a:b + 1].max()),
            "response_peak_cross_track_m": _f(w["cross_track_m"].abs().max()) if len(w) else None,
            "response_max_steer_change": _f(dsteer),
            "terminating_event_in_window": term,
        })
    return bursts


def derive_outcome(trial: Trial, loc: dict | None, drv: dict | None,
                   th: dict = DEFAULT_THRESHOLDS) -> tuple[str, list[str]]:
    """Protocol outcome priority. Returns (outcome, notes)."""
    notes = []
    runner = trial.summary.get("outcome") if trial.summary else None
    if not trial.scorable or trial.summary.get("infrastructure_error"):
        # A stale 'completed' summary cannot override malformed/missing telemetry.
        return 'infrastructure_error', notes
    elif drv["collisions"]:
        derived = "collision"
    elif trial.arm == "orb_slam3" and loc and loc.get("map_resets"):
        derived = "map_reset"
    elif trial.summary.get("tracking_timeout"):
        derived = "tracking_timeout"
    elif drv["lane_departure"]:
        derived = "lane_departure"
    elif (drv["completion"] or 0) >= th["completion_threshold"]:
        derived = "completed"
    else:
        derived = "stalled"
        if trial.arm == "orb_slam3" and loc and loc.get("tracking_loss_episodes"):
            notes.append("ended with tracking loss; runner did not flag timeout")
    if runner and runner != derived:
        notes.append(f"runner outcome '{runner}' != derived '{derived}'; using runner")
        return runner, notes
    return derived, notes


def failure_time(df: pd.DataFrame, outcome: str) -> float | None:
    if outcome in ("completed", "infrastructure_error"):
        return None
    t = df["time_s"]
    if outcome == "collision":
        hit = df.index[df["collision_count"].diff().fillna(df["collision_count"]) > 0]
    elif outcome == "lane_departure":
        hit = df.index[df["lane_departure"] > 0]
    elif outcome == "map_reset":
        hit = df.index[df["map_reset"] == 1]
    else:
        return _f(t.iloc[-1])
    return _f(t.loc[hit[0]]) if len(hit) else _f(t.iloc[-1])


def analyze_trial(trial: Trial, th: dict = DEFAULT_THRESHOLDS) -> dict:
    res: dict[str, Any] = {
        "arm": trial.arm, "scorable": trial.scorable,
        "issues": trial.issues, "missing_files": trial.missing_files,
    }
    if not trial.scorable:
        res["outcome"], res["outcome_notes"] = derive_outcome(trial, None, None, th)
        return res
    df = trial.df
    drv, loc = driving_metrics(df, trial.policy), localization_metrics(df)
    outcome, notes = derive_outcome(trial, loc, drv, th)
    terminal_time = failure_time(df, outcome)
    if outcome not in ('completed', 'infrastructure_error') and trial.summary.get('outcome') == outcome and trial.summary.get('sim_seconds') is not None:
        terminal_time = _f(trial.summary['sim_seconds'])
    if 'initialization' in trial.summary:
        loc['initialization'] = trial.summary['initialization']
    bursts = find_error_bursts(df, th)
    for burst in bursts:
        burst['lane_boundary_event_in_window'] = burst['terminating_event_in_window']
        burst['terminating_event_in_window'] = bool(terminal_time is not None and
            burst['start_s'] <= terminal_time <= burst['end_s'] + th['burst_response_window_s'])
        burst['response_followup_available_s'] = min(th['burst_response_window_s'], max(0., float(df['time_s'].iloc[-1]) - burst['end_s']))
    res.update({
        "outcome": outcome, "outcome_notes": notes,
        "time_to_failure_s": terminal_time,
        "driving": drv,
        "localization": loc,
        "localization_role": "control pose" if trial.arm == "orb_slam3" else "shadow estimator (diagnostic only)",
        "timing": timing_metrics(df),
        "error_bursts": bursts,
    })
    return res


def analyze_pair(pair_dir: Path, th: dict = DEFAULT_THRESHOLDS) -> tuple[dict, dict]:
    """Returns (result dict, {arm: Trial})."""
    pair_dir = Path(pair_dir)
    manifest, trials, issues = load_pair(pair_dir)
    out = {
        "pair_dir": str(pair_dir),
        "run_id": manifest.get("run_id", pair_dir.name),
        "condition_id": manifest.get("condition_id"),
        "repetition": manifest.get("repetition"),
        "seed": manifest.get("seed"),
        "kind": manifest.get("kind", "unlabeled"),
        "thresholds": th,
        "pair_issues": issues,
        "trials": {arm: analyze_trial(trials[arm], th) for arm in ARMS},
    }
    gt = out["trials"]["ground_truth"]
    out["gt_valid_control"] = gt["outcome"] == "completed"
    if not out["gt_valid_control"]:
        out["pair_issues"].append(
            f"GT arm outcome '{gt['outcome']}': SLAM result in this pair is not interpretable")
    return out, trials


# --------------------------------------------------------------------------
# Writing: per-pair report
# --------------------------------------------------------------------------
def _fmt(v, unit=""):
    if v is None:
        return "n/a"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return f"{v:.3f}{unit}" if abs(v) < 100 else f"{v:.1f}{unit}"
    return f"{v}{unit}"


def comparison_markdown(res: dict) -> str:
    rows = [
        ("Outcome", lambda r: r["outcome"]),
        ("Route completion", lambda r: r.get("driving", {}).get("completion")),
        ("Time to failure (s)", lambda r: r.get("time_to_failure_s")),
        ("Cross-track RMSE (m)", lambda r: r.get("driving", {}).get("cross_track_rmse_m")),
        ("Cross-track p95 (m)", lambda r: r.get("driving", {}).get("cross_track_p95_m")),
        ("Cross-track max (m)", lambda r: r.get("driving", {}).get("cross_track_max_m")),
        ("Collisions", lambda r: r.get("driving", {}).get("collisions")),
        ("Lane-invasion events", lambda r: r.get("driving", {}).get("lane_invasions")),
        ("Lane departure (proxy)", lambda r: r.get("driving", {}).get("lane_departure")),
        ("ORB valid-pose fraction", lambda r: r.get("localization", {}).get("valid_pose_fraction")),
        ("ORB position error RMSE (m)", lambda r: r.get("localization", {}).get("position_error_rmse_m")),
        ("ORB heading error p95 (deg)", lambda r: r.get("localization", {}).get("heading_error_p95_deg")),
        ("Tracking-loss episodes", lambda r: r.get("localization", {}).get("tracking_loss_episodes")),
        ("Longest tracking loss (s)", lambda r: r.get("localization", {}).get("tracking_loss_longest_s")),
        ("Map resets", lambda r: r.get("localization", {}).get("map_resets")),
        ("Error bursts", lambda r: len(r["error_bursts"]) if "error_bursts" in r else None),
        ("ORB tracking ms (mean)", lambda r: r.get("timing", {}).get("tracking_ms_mean")),
        ("Round-trip ms (p95)", lambda r: r.get("timing", {}).get("roundtrip_ms_p95")),
    ]
    gt, sl = res["trials"]["ground_truth"], res["trials"]["orb_slam3"]
    lines = [
        f"# Pair {res['run_id']}",
        "",
        f"Condition: `{res['condition_id']}` · repetition {res['repetition']} · "
        f"seed {res['seed']} · kind `{res['kind']}`",
        "",
        "| Metric | Ground-truth control | ORB-SLAM3 control |",
        "|---|---|---|",
    ]
    for name, get in rows:
        lines.append(f"| {name} | {_fmt(get(gt))} | {_fmt(get(sl))} |")
    lines += [
        "",
        "ORB metrics in the ground-truth column describe a shadow estimator "
        "(diagnostic only), not error in the control pose.",
        "Completion and outcome must be read together with cross-track error: "
        "an early stop can produce a small RMSE.",
        "Timing is wall-clock and is not injected as control delay.",
    ]
    issues = list(res["pair_issues"])
    for arm in ARMS:
        r = res["trials"][arm]
        issues += [f"{arm}: {i}" for i in r["issues"] + r.get("outcome_notes", [])]
        if r["missing_files"]:
            issues.append(f"{arm}: missing files: {', '.join(r['missing_files'])}")
    if issues:
        lines += ["", "## Issues", ""] + [f"- {i}" for i in issues]
    if sl.get("error_bursts"):
        lines += ["", "## SLAM-arm error bursts", "",
                  "| Start (s) | Dur (s) | Trigger | Peak pos (m) | Peak hdg (deg) | Peak XTE to end+2 s (m) | Terminating? |",
                  "|---|---|---|---|---|---|---|"]
        for b in sl["error_bursts"]:
            lines.append(f"| {_fmt(b['start_s'])} | {_fmt(b['duration_s'])} | {b['trigger']} | "
                         f"{_fmt(b['peak_position_error_m'])} | {_fmt(b['peak_heading_error_deg'])} | "
                         f"{_fmt(b['response_peak_cross_track_m'])} | {_fmt(b['terminating_event_in_window'])} |")
    return "\n".join(lines) + "\n"


def _load_route(pair_dir: Path, manifest: dict) -> pd.DataFrame | None:
    points = manifest.get('route', {}).get('points')
    if points:
        return pd.DataFrame(points, columns=['x', 'y', 'z'][:len(points[0])])
    cands = [pair_dir / "route.csv"]
    if manifest.get("route_file"):
        cands.append(Path(manifest["route_file"]))
    for c in cands:
        if c.exists():
            try:
                r = pd.read_csv(c)
                if {"x", "y"} <= set(r.columns):
                    return r
            except Exception:
                pass
    return None


def comparison_figure(res: dict, trials: dict[str, Trial], out_png: Path,
                      route: pd.DataFrame | None = None) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"ground_truth": "#4a4a4a", "orb_slam3": "#d1495b"}
    labels = {"ground_truth": "GT control", "orb_slam3": "ORB-SLAM3 control"}
    fig = plt.figure(figsize=(13, 10), constrained_layout=True)
    gs = fig.add_gridspec(4, 2, height_ratios=[1.4, 1, 1, 0.7])
    ax_path = fig.add_subplot(gs[0:2, 0])
    ax_xte = fig.add_subplot(gs[0, 1])
    ax_pos = fig.add_subplot(gs[1, 1], sharex=ax_xte)
    ax_hdg = fig.add_subplot(gs[2, :], sharex=ax_xte)
    ax_tl = fig.add_subplot(gs[3, :], sharex=ax_xte)

    if route is not None:
        ax_path.plot(route["x"], route["y"], color="#9ecae1", lw=6, alpha=0.6, label="reference route")
    for arm in ARMS:
        t = trials[arm]
        if not t.scorable:
            continue
        df = t.df
        ax_path.plot(df["gt_x"], df["gt_y"], color=colors[arm], lw=1.6, label=f"{labels[arm]} (true path)")
        ax_path.plot(df["gt_x"].iloc[-1], df["gt_y"].iloc[-1], "x", color=colors[arm], ms=10, mew=2)
        ax_xte.plot(df["time_s"], df["cross_track_m"], color=colors[arm], lw=1.2, label=labels[arm])
        if arm == "orb_slam3":
            v = df["localization_valid"] == 1
            pe = df["position_error_m"].where(v)
            he = df["heading_error_deg"].abs().where(v)
            ax_pos.plot(df["time_s"], pe, color=colors[arm], lw=1.2)
            ax_hdg.plot(df["time_s"], he, color=colors[arm], lw=1.2)
    ax_pos.axhline(res["thresholds"]["burst_position_m"], ls="--", color="gray", lw=0.8)
    ax_hdg.axhline(res["thresholds"]["burst_heading_deg"], ls="--", color="gray", lw=0.8)
    ax_path.set_aspect("equal", adjustable="datalim")
    ax_path.set_title("Vehicle paths (CARLA ground truth); x = end")
    ax_path.set_xlabel("x (m)"); ax_path.set_ylabel("y (m)")
    ax_path.legend(fontsize=8, loc="best")
    ax_xte.set_title("Cross-track error"); ax_xte.set_ylabel("m"); ax_xte.legend(fontsize=8)
    ax_xte.axhline(0, color="black", lw=0.5)
    ax_pos.set_title("SLAM-arm position error (valid frames only)"); ax_pos.set_ylabel("m")
    ax_hdg.set_title("SLAM-arm |heading error| (valid frames only)"); ax_hdg.set_ylabel("deg")

    # Failure timeline for the SLAM arm
    ax_tl.set_title("SLAM-arm timeline")
    ax_tl.set_yticks([]); ax_tl.set_xlabel("simulation time (s)")
    sl, slr = trials["orb_slam3"], res["trials"]["orb_slam3"]
    if sl.scorable:
        df = sl.df
        t = df["time_s"].to_numpy()
        dt = _dt(df)
        valid = (df["localization_valid"] == 1).to_numpy()
        for a, b in _runs(~valid):
            ax_tl.axvspan(t[a], t[b] + dt, ymin=0.55, ymax=0.95, color="#f4a261", alpha=0.8)
        for bst in slr["error_bursts"]:
            ax_tl.axvspan(bst["start_s"], bst["end_s"] + dt, ymin=0.05, ymax=0.45, color="#d1495b", alpha=0.6)
        for tr in t[(df["map_reset"] == 1).to_numpy()]:
            ax_tl.axvline(tr, color="purple", lw=2)
        if slr.get("time_to_failure_s") is not None:
            ax_tl.axvline(slr["time_to_failure_s"], color="black", lw=2, ls="--")
        from matplotlib.patches import Patch
        from matplotlib.lines import Line2D
        ax_tl.legend(handles=[
            Patch(color="#f4a261", label="localization invalid"),
            Patch(color="#d1495b", alpha=0.6, label="error burst"),
            Line2D([], [], color="purple", lw=2, label="map reset"),
            Line2D([], [], color="black", ls="--", lw=2, label=f"end: {slr['outcome']}"),
        ], fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.45), ncol=4, frameon=False)
    else:
        ax_tl.text(0.5, 0.5, f"SLAM trial not scorable: {slr['outcome']}", ha="center",
                   va="center", transform=ax_tl.transAxes)

    gt_o, sl_o = res["trials"]["ground_truth"]["outcome"], slr["outcome"]
    fig.suptitle(f"{res['run_id']}  |  {res['condition_id']} rep {res['repetition']}  |  "
                 f"GT: {gt_o}   SLAM: {sl_o}", fontsize=12)
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def write_pair_report(pair_dir: Path, th: dict = DEFAULT_THRESHOLDS, output_dir=None) -> dict:
    pair_dir = Path(pair_dir)
    destination = Path(output_dir) if output_dir is not None else pair_dir / 'evaluation'
    destination.mkdir(parents=True, exist_ok=True)
    res, trials = analyze_pair(pair_dir, th)
    manifest = _read_json(pair_dir / "manifest.json", [])
    (destination / "comparison.json").write_text(json.dumps(res, indent=2, allow_nan=False))
    (destination / "comparison.md").write_text(comparison_markdown(res))
    comparison_figure(res, trials, destination / "comparison.png", _load_route(pair_dir, manifest))
    return res


# --------------------------------------------------------------------------
# Aggregation across repetitions
# --------------------------------------------------------------------------
def find_pairs(results_root: Path) -> list[Path]:
    root = Path(results_root)
    return sorted(p.parent for p in root.rglob("manifest.json")) + sorted(
        p for p in root.iterdir() if p.is_dir() and not (p / "manifest.json").exists()
        and any((p / a).exists() for a in ARMS))


def aggregate(results_root: Path, th: dict = DEFAULT_THRESHOLDS,
              include_kinds=("formal",), pair_paths=None) -> pd.DataFrame:
    rows = []
    for pair in (find_pairs(results_root) if pair_paths is None else pair_paths):
        res, _ = analyze_pair(pair, th)
        for arm in ARMS:
            r = res["trials"][arm]
            d, l = r.get("driving", {}), r.get("localization", {})
            rows.append({
                "run_id": res["run_id"], "condition_id": res["condition_id"],
                "repetition": res["repetition"], "seed": res["seed"], "kind": res["kind"],
                "arm": arm, "outcome": r["outcome"],
                "gt_valid_control": res["gt_valid_control"],
                "completion": d.get("completion"),
                "time_to_failure_s": r.get("time_to_failure_s"),
                "cross_track_rmse_m": d.get("cross_track_rmse_m"),
                "cross_track_p95_m": d.get("cross_track_p95_m"),
                "cross_track_max_m": d.get("cross_track_max_m"),
                "valid_pose_fraction": l.get("valid_pose_fraction"),
                "position_error_rmse_m": l.get("position_error_rmse_m"),
                "heading_error_p95_deg": l.get("heading_error_p95_deg"),
                "tracking_loss_episodes": l.get("tracking_loss_episodes"),
                "map_resets": l.get("map_resets"),
                "n_error_bursts": len(r.get("error_bursts", [])) if r["scorable"] else None,
                "issues": "; ".join(r["issues"]),
            })
    df = pd.DataFrame(rows)
    if include_kinds and len(df):
        df = df[df["kind"].isin(include_kinds)]
    return df


def summarize(per_trial: pd.DataFrame) -> pd.DataFrame:
    """Per (condition, arm): n, outcome counts, mean and min–max. Infra errors excluded from stats, counted separately."""
    out = []
    for (cond, arm), g in per_trial.groupby(["condition_id", "arm"], dropna=False):
        ok = g[g["outcome"] != "infrastructure_error"]
        row = {"condition_id": cond, "arm": arm, "n_trials": len(g),
               "n_infrastructure_error": int((g["outcome"] == "infrastructure_error").sum()),
               "n_completed": int((ok["outcome"] == "completed").sum()),
               "n_algorithm_failures": int((ok["outcome"] != "completed").sum()),
               "outcomes": ", ".join(f"{k}:{v}" for k, v in ok["outcome"].value_counts().items())}
        for m in ["completion", "cross_track_rmse_m", "cross_track_max_m",
                  "valid_pose_fraction", "position_error_rmse_m", "tracking_loss_episodes"]:
            s = pd.to_numeric(ok[m], errors="coerce").dropna()
            row[f"{m}_mean"] = _f(s.mean()) if len(s) else None
            row[f"{m}_min"] = _f(s.min()) if len(s) else None
            row[f"{m}_max"] = _f(s.max()) if len(s) else None
            row[f"{m}_values"] = ", ".join(f"{x:.3g}" for x in s)
        out.append(row)
    return pd.DataFrame(out)


def write_aggregate_report(results_root: Path, out_dir: Path,
                           th: dict = DEFAULT_THRESHOLDS, include_kinds=("formal",), pair_paths=None) -> pd.DataFrame:
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    per = aggregate(results_root, th, include_kinds, pair_paths)
    per.to_csv(out_dir / "per_trial.csv", index=False)
    if len(per) == 0:
        (out_dir / "summary.md").write_text("# Summary\n\nNo runs matched.\n")
        return per
    summ = summarize(per)
    summ.to_csv(out_dir / "summary_by_condition.csv", index=False)
    lines = ["# Summary across repetitions", "",
             f"Kinds included: {', '.join(include_kinds)}. Infrastructure errors are "
             "counted but excluded from statistics. Values are mean [min–max].", "",
             "| Condition | Arm | n | Completed | Algo failures | Infra errors | Completion | XTE RMSE (m) | Valid pose | Pos err RMSE (m) |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    def mm(r, m):
        if r[f"{m}_mean"] is None:
            return "n/a"
        return f"{r[f'{m}_mean']:.3g} [{r[f'{m}_min']:.3g}–{r[f'{m}_max']:.3g}]"
    for _, r in summ.iterrows():
        lines.append(f"| {r.condition_id} | {r.arm} | {r.n_trials} | {r.n_completed} | "
                     f"{r.n_algorithm_failures} | {r.n_infrastructure_error} | {mm(r,'completion')} | "
                     f"{mm(r,'cross_track_rmse_m')} | {mm(r,'valid_pose_fraction')} | "
                     f"{mm(r,'position_error_rmse_m')} |")
    invalid = per[(per["arm"] == "ground_truth") & (~per["gt_valid_control"])]
    if len(invalid):
        lines += ["", "**Pairs where the GT arm did not complete (SLAM result not interpretable):** "
                  + ", ".join(invalid["run_id"])]
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n")
    return per
