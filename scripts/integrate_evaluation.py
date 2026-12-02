"""Join Bhavdeep's offline evaluator to the actual recorded demo campaign."""
import argparse
import hashlib
import json
from pathlib import Path

from carla_demo import analysis

PROJECT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def integrate(suite, baseline):
    suite, baseline = Path(suite).resolve(), Path(baseline).resolve()
    pairs = [('baseline_day', baseline), ('rain', suite / 'rain'),
             ('low_light', suite / 'low_light'), ('high_speed', suite / 'higher_speed')]
    matrix = json.loads((PROJECT / 'configs/experiment_matrix.proposed.json').read_text())
    matrix['status'] = 'Demo parameters frozen from recorded November 30 runs; 24-drive formal study remains planned, not executed.'
    matrix['fixed_across_all_runs']['route'] = 'configs/routes/town02_demo.json'
    matrix['original_proposal'] = 'configs/experiment_matrix.proposed.json'
    matrix['demo_runs'] = []
    for planned in matrix['runs']:
        planned['status'] = 'planned_not_executed'
    clear_weather = json.loads((suite / 'higher_speed/manifest.json').read_text())['expected_weather']
    checks = []
    for condition, directory in pairs:
        manifest_path = directory / 'manifest.json'
        manifest = json.loads(manifest_path.read_text())
        source_id = directory.name if condition == 'baseline_day' else suite.name
        metadata = {'run_id': manifest.get('run_id', f'demo_{source_id}_{condition}_r1'), 'condition_id': condition,
            'repetition': 1, 'seed': manifest['config']['seed'], 'kind': 'demo',
            'source_manifest_sha256': digest(manifest_path),
            'origin': 'Explicit integration metadata for the November 30 demo campaign. Original execution manifest is preserved.'}
        (directory / 'evaluation_metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
        raw_files = [directory / 'comparison.json', directory / 'comparison.mp4']
        raw_files += [directory / arm / name for arm in analysis.ARMS for name in ['telemetry.csv', 'summary.json']]
        before = {str(path): digest(path) for path in raw_files}
        result = analysis.write_pair_report(directory)
        for arm in analysis.ARMS:
            raw = json.loads((directory / arm / 'summary.json').read_text())
            scored = result['trials'][arm]
            if not scored['scorable'] or scored['outcome'] != raw['outcome']:
                raise RuntimeError(f'{condition}/{arm}: evaluator disagrees with the recorded run')
            comparisons = [('cross_track_rmse_m', scored['driving']['cross_track_rmse_m'], raw['cross_track_m']['rmse']),
                ('completion', scored['driving']['completion'], raw['route_completion']),
                ('availability', scored['localization']['valid_pose_fraction'], raw['tracking_availability'])]
            for metric, value, expected in comparisons:
                if abs(value - expected) > .000051:
                    raise RuntimeError(f'{condition}/{arm}: {metric} differs from raw telemetry summary')
            checks.append({'condition': condition, 'arm': arm, 'outcome': scored['outcome'], 'metrics_agree': True})
        if before != {str(path): digest(path) for path in raw_files}:
            raise RuntimeError('Evaluator modified raw results or videos')
        specification = next(c for c in matrix['conditions'] if c['condition_id'] == condition)
        specification['target_speed_mps'] = manifest['config']['controller']['speed_mps']
        specification['weather'] = manifest.get('expected_weather', clear_weather)
        specification['description'] = manifest.get('scenario', {}).get('label', 'ClearNoon baseline')
        specification['parameter_status'] = 'recorded_demo_settings'
        matrix['demo_runs'].append(dict(metadata, directory=str(directory), ground_truth_completed=result['gt_valid_control']))
    (PROJECT / 'configs/experiment_matrix.json').write_text(json.dumps(matrix, indent=2) + '\n')
    (suite / 'experiment_matrix_snapshot.json').write_text(json.dumps(matrix, indent=2) + '\n')
    per = analysis.write_aggregate_report(suite, suite / 'evaluation_summary', include_kinds=('demo',), pair_paths=[p for _, p in pairs])
    if len(per) != 8:
        raise RuntimeError('Expected eight real trial rows; synthetic fixtures must not enter demo output')
    validation = {'status': 'passed', 'actual_trials': len(per), 'checks': checks,
        'raw_artifacts_unchanged': True, 'synthetic_fixtures_included': False,
        'formal_runs_executed': 0, 'evaluator_source_sha256': digest(PROJECT / 'src/carla_demo/analysis.py')}
    (suite / 'integration_validation.json').write_text(json.dumps(validation, indent=2) + '\n')
    print(f'Integrated evaluation passed for eight actual trial records: {suite}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    parser.add_argument('--baseline', type=Path, default=PROJECT / 'results/carla/20261201T020831Z')
    args = parser.parse_args()
    integrate(args.suite, args.baseline)
