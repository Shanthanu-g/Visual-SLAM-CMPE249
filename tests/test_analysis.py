"""Tests for src/carla_demo/analysis.py using SYNTHETIC fixtures only."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))

from carla_demo import analysis  # noqa: E402
import make_fixtures  # noqa: E402


@pytest.fixture(scope="module")
def fx(tmp_path_factory):
    root = tmp_path_factory.mktemp("carla")
    make_fixtures.build(root)
    return root


def pair(fx, name):
    res, _ = analysis.analyze_pair(fx / name)
    return res


def test_normal_pair_outcomes(fx):
    r = pair(fx, "FIXTURE_baseline_r1")
    assert r["trials"]["ground_truth"]["outcome"] == "completed"
    assert r["trials"]["orb_slam3"]["outcome"] == "lane_departure"
    assert r["gt_valid_control"] is True
    assert r["trials"]["orb_slam3"]["time_to_failure_s"] == pytest.approx(945 * 0.05, abs=0.01)


def test_error_burst_detected_with_response(fx):
    bursts = pair(fx, "FIXTURE_baseline_r1")["trials"]["orb_slam3"]["error_bursts"]
    assert len(bursts) == 1
    b = bursts[0]
    assert b["start_s"] == pytest.approx(40.0, abs=0.01)
    assert b["duration_s"] == pytest.approx(2.0, abs=0.06)
    assert b["trigger"] == "both"
    assert b["response_peak_cross_track_m"] > 1.0


def test_tracking_loss_excludes_init_and_never_zero_fills(fx):
    loc = pair(fx, "FIXTURE_baseline_r1")["trials"]["orb_slam3"]["localization"]
    assert loc["tracking_loss_episodes"] == 1          # init gap not counted
    assert loc["tracking_loss_longest_s"] == pytest.approx(1.0, abs=0.06)
    assert loc["initialization_s"] == pytest.approx(0.5, abs=0.06)
    assert loc["position_error_mean_m"] > 0.1          # NaN frames not averaged in as 0


def test_map_reset_outcome(fx):
    r = pair(fx, "FIXTURE_lowlight_r1")["trials"]["orb_slam3"]
    assert r["outcome"] == "map_reset"
    assert r["localization"]["map_resets"] == 1


def test_missing_arm_is_infrastructure_error(fx):
    r = pair(fx, "FIXTURE_lowlight_r2")["trials"]["orb_slam3"]
    assert r["outcome"] == "infrastructure_error"
    assert "driving" not in r                          # no fake zero metrics
    assert any("missing" in i for i in r["issues"])


def test_malformed_telemetry_is_infrastructure_error(fx):
    r = pair(fx, "FIXTURE_rain_r1")["trials"]["orb_slam3"]
    assert r["outcome"] == "infrastructure_error"
    assert r["scorable"] is False


def test_early_stop_not_reported_as_success(fx):
    r = pair(fx, "FIXTURE_rain_r2")["trials"]["orb_slam3"]
    assert r["outcome"] == "stalled"
    assert r["driving"]["completion"] < 0.2
    assert r["driving"]["cross_track_rmse_m"] < 0.05   # the trap: tiny error, failed run


def test_runner_outcome_overrides_and_is_flagged(fx, tmp_path):
    src = fx / "FIXTURE_baseline_r2"
    import shutil
    dst = tmp_path / "p"; shutil.copytree(src, dst)
    (dst / "orb_slam3" / "summary.json").write_text(json.dumps({"outcome": "tracking_timeout"}))
    r, _ = analysis.analyze_pair(dst)
    s = r["trials"]["orb_slam3"]
    assert s["outcome"] == "tracking_timeout"
    assert any("!=" in n for n in s["outcome_notes"])


def test_write_pair_report_outputs(fx):
    p = fx / "FIXTURE_baseline_r1"
    analysis.write_pair_report(p)
    for f in ("comparison.json", "comparison.md", "comparison.png"):
        assert (p / 'evaluation' / f).exists() and (p / 'evaluation' / f).stat().st_size > 0
    md = (p / 'evaluation' / "comparison.md").read_text()
    assert "shadow estimator" in md and "lane_departure" in md
    json.loads((p / 'evaluation' / "comparison.json").read_text())


def test_report_handles_infra_pair(fx):
    p = fx / "FIXTURE_rain_r1"
    res = analysis.write_pair_report(p)
    assert "Issues" in (p / 'evaluation' / "comparison.md").read_text()
    assert (p / 'evaluation' / "comparison.png").exists()


def test_aggregate_excludes_pilots_and_counts_infra(fx, tmp_path):
    per = analysis.write_aggregate_report(fx, tmp_path / "s")
    assert "FIXTURE_pilot" not in set(per["run_id"])
    summ = analysis.summarize(per)
    ll = summ[(summ.condition_id == "low_light") & (summ.arm == "orb_slam3")].iloc[0]
    assert ll.n_trials == 2 and ll.n_infrastructure_error == 1 and ll.n_algorithm_failures == 1
    assert (tmp_path / "s" / "summary.md").exists()


@pytest.mark.parametrize('corruption', ['non_numeric_time', 'duplicate_time', 'reversed_time'])
def test_bad_telemetry_cannot_be_rescued_by_completed_summary(fx, tmp_path, corruption):
    import shutil
    import pandas as pd
    p = tmp_path / corruption
    shutil.copytree(fx / 'FIXTURE_baseline_r2', p)
    path = p / 'orb_slam3/telemetry.csv'
    df = pd.read_csv(path)
    if corruption == 'non_numeric_time':
        df['time_s'] = df['time_s'].astype(object)
        df.loc[20, 'time_s'] = 'invalid'
    elif corruption == 'duplicate_time':
        df.loc[20, 'time_s'] = df.loc[19, 'time_s']
    else:
        df.loc[20, 'time_s'] = -1.
    df.to_csv(path, index=False)
    (p / 'orb_slam3/summary.json').write_text(json.dumps({'outcome': 'completed'}))
    result, _ = analysis.analyze_pair(p)
    assert result['trials']['orb_slam3']['outcome'] == 'infrastructure_error'
    assert result['trials']['orb_slam3']['scorable'] is False


def test_transient_corridor_flag_is_not_sustained_lane_departure(fx, tmp_path):
    import shutil
    import pandas as pd
    p = tmp_path / 'transient'
    shutil.copytree(fx / 'FIXTURE_baseline_r2', p)
    manifest = json.loads((p / 'manifest.json').read_text())
    manifest['config'] = {'lane_departure_duration_s': .5}
    (p / 'manifest.json').write_text(json.dumps(manifest))
    path = p / 'orb_slam3/telemetry.csv'
    df = pd.read_csv(path)
    df.loc[30:33, 'lane_departure'] = 1
    df.to_csv(path, index=False)
    result, _ = analysis.analyze_pair(p)
    metrics = result['trials']['orb_slam3']
    assert metrics['driving']['lane_boundary_exceeded'] is True
    assert metrics['driving']['lane_departure'] is False
    assert metrics['outcome'] == 'completed'


def test_persistent_map_reset_flag_counts_one_reset(fx, tmp_path):
    import shutil
    import pandas as pd
    p = tmp_path / 'reset'
    shutil.copytree(fx / 'FIXTURE_lowlight_r1', p)
    path = p / 'orb_slam3/telemetry.csv'
    df = pd.read_csv(path)
    df.loc[595:, 'map_reset'] = 1
    df.loc[595:, 'map_id'] = 1
    df.to_csv(path, index=False)
    result, _ = analysis.analyze_pair(p)
    assert result['trials']['orb_slam3']['localization']['map_resets'] == 1


def test_evaluation_cannot_overwrite_runner_comparison(fx, tmp_path):
    import shutil
    p = tmp_path / 'safe'
    shutil.copytree(fx / 'FIXTURE_baseline_r2', p)
    original = '{"raw_runner_result": true}'
    (p / 'comparison.json').write_text(original)
    analysis.write_pair_report(p)
    assert (p / 'comparison.json').read_text() == original
    assert (p / 'evaluation/comparison.json').exists()
