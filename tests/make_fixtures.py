"""
SYNTHETIC test fixtures for the analysis code. NOT EXPERIMENTAL DATA.
Numbers produced here must never appear in results, tables, or slides.

Usage: python tests/make_fixtures.py <out_dir>
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

DT = 0.05  # 20 Hz sim step


def _route(n):
    # straight 40 m, then a 90-degree left bend of radius 15 m, then straight
    s = np.linspace(0, 1, n)
    pts = []
    for u in s:
        d = u * (40 + np.pi * 15 / 2 + 30)
        if d < 40:
            pts.append((d, 0.0, 0.0))
        elif d < 40 + np.pi * 15 / 2:
            a = (d - 40) / 15
            pts.append((40 + 15 * np.sin(a), 15 - 15 * np.cos(a), a))
        else:
            e = d - 40 - np.pi * 15 / 2
            pts.append((55.0, 15 + e, np.pi / 2))
    return np.array(pts)


def make_trial(n_total, stop_at=None, xte_scale=0.05, loss=None, burst=None,
               map_reset_at=None, lane_dep_at=None, seed=0):
    rng = np.random.default_rng(seed)
    n = stop_at or n_total
    r = _route(n_total)[:n]
    t = np.arange(n) * DT
    xte = xte_scale * np.sin(t * 0.7) + rng.normal(0, xte_scale / 5, n)
    pe = np.abs(rng.normal(0.25, 0.08, n))
    he = rng.normal(0, 1.0, n)
    valid = np.ones(n, int)
    valid[:10] = 0  # initialization
    if burst:
        a, b = burst
        pe[a:b] = np.linspace(1.2, 2.5, b - a)
        he[a:b] = np.linspace(4, 9, b - a)
        xte[b:b + 30] += np.linspace(0.3, 1.4, len(xte[b:b + 30]))
    if loss:
        a, b = loss
        valid[a:b] = 0
    lane_dep = np.zeros(n, int)
    if lane_dep_at:
        lane_dep[lane_dep_at:] = 1
    mr = np.zeros(n, int)
    if map_reset_at:
        mr[map_reset_at] = 1
    df = pd.DataFrame({
        "frame": np.arange(n) + 1000, "time_s": t,
        "gt_x": r[:, 0] - xte * np.sin(r[:, 2]), "gt_y": r[:, 1] + xte * np.cos(r[:, 2]),
        "gt_yaw_rad": r[:, 2],
        "est_x": r[:, 0] + pe, "est_y": r[:, 1], "est_yaw_rad": r[:, 2] + np.radians(he),
        "position_error_m": pe, "heading_error_deg": he,
        "cross_track_m": xte, "completion": np.arange(1, n + 1) / n_total,
        "speed_mps": 3.0, "steer": np.gradient(xte) * -5, "throttle": 0.4, "brake": 0.0,
        "tracking_state": np.where(valid == 1, 2, 1), "map_id": 0,
        "localization_valid": valid, "map_reset": mr,
        "tracking_ms": rng.normal(28, 4, n), "roundtrip_ms": rng.normal(41, 6, n),
        "lane_departure": lane_dep, "collision_count": 0, "lane_invasion_count": 0,
    })
    # Invalid frames carry NaN estimates, never zeros
    for c in ("est_x", "est_y", "est_yaw_rad", "position_error_m", "heading_error_deg"):
        df.loc[df["localization_valid"] == 0, c] = np.nan
    return df


def write_pair(root: Path, run_id, condition, rep, gt_df, slam_df, kind="formal",
               slam_summary=None, skip_slam=False, corrupt_slam=False):
    p = root / run_id
    (p / "ground_truth").mkdir(parents=True, exist_ok=True)
    (p / "manifest.json").write_text(json.dumps({
        "run_id": run_id, "condition_id": condition, "repetition": rep,
        "seed": 248 + rep, "kind": kind, "SYNTHETIC_FIXTURE": True}, indent=2))
    gt_df.to_csv(p / "ground_truth" / "telemetry.csv", index=False)
    (p / "ground_truth" / "summary.json").write_text("{}")
    if skip_slam:
        return
    (p / "orb_slam3").mkdir(exist_ok=True)
    if corrupt_slam:
        (p / "orb_slam3" / "telemetry.csv").write_text("frame,time_s\n1,garbage\n")
    else:
        slam_df.to_csv(p / "orb_slam3" / "telemetry.csv", index=False)
    (p / "orb_slam3" / "summary.json").write_text(json.dumps(slam_summary or {}))


def build(root: Path):
    N = 1600  # 80 s drive
    # 1) Normal pair: GT completes; SLAM has a burst then lane departure at the bend
    write_pair(root, "FIXTURE_baseline_r1", "baseline_day", 1,
               make_trial(N, seed=1),
               make_trial(N, stop_at=950, xte_scale=0.12, burst=(800, 840),
                          loss=(860, 880), lane_dep_at=945, seed=2))
    # 2) Both complete
    write_pair(root, "FIXTURE_baseline_r2", "baseline_day", 2,
               make_trial(N, seed=3), make_trial(N, xte_scale=0.15, seed=4))
    # 3) SLAM map reset, runner flags tracking issue
    write_pair(root, "FIXTURE_lowlight_r1", "low_light", 1,
               make_trial(N, seed=5),
               make_trial(N, stop_at=600, loss=(500, 590), map_reset_at=595, seed=6))
    # 4) Infrastructure failure: SLAM arm directory missing
    write_pair(root, "FIXTURE_lowlight_r2", "low_light", 2,
               make_trial(N, seed=7), None, skip_slam=True)
    # 5) Malformed SLAM telemetry
    write_pair(root, "FIXTURE_rain_r1", "rain", 1,
               make_trial(N, seed=8), None, corrupt_slam=True)
    # 6) Early stop with tiny RMSE (the "looks good but isn't" trap)
    write_pair(root, "FIXTURE_rain_r2", "rain", 2,
               make_trial(N, seed=9), make_trial(N, stop_at=200, xte_scale=0.02, seed=10))
    # 7) Pilot run, should be excluded from formal aggregate
    write_pair(root, "FIXTURE_pilot", "baseline_day", 0,
               make_trial(N, seed=11), make_trial(N, seed=12), kind="pilot")


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "tests/fixtures/carla")
    build(out)
    print(f"Synthetic fixtures written to {out}")
