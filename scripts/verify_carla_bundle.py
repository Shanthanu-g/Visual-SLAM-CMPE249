"""Audit a saved demo pair against its telemetry, provenance, and encoded videos."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def video_info(path, width, height):
    info = json.loads(subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
        'stream=codec_name,width,height,avg_frame_rate,nb_frames:format=duration', '-of', 'json', str(path)]))
    stream = info['streams'][0]
    check((stream['width'], stream['height']) == (width, height), f'Incorrect video dimensions: {path}')
    check(float(info['format']['duration']) > 0, f'Empty video: {path}')
    return info


def verify(directory):
    directory = directory.resolve()
    project = Path(__file__).resolve().parents[1]
    manifest = json.loads((directory / 'manifest.json').read_text())
    provenance = directory / 'provenance'
    def saved(name, *alternatives):
        for candidate in [provenance / name, *[provenance / p for p in alternatives]]:
            if candidate.exists():
                return candidate
        return project / name
    check(digest(saved('configs/carla_demo.json', 'config.json')) == manifest['config_sha256'], 'Base config hash mismatch')
    check(digest(saved('configs/routes/town02_demo.json', 'route.json')) == manifest['route_sha256'], 'Route hash mismatch')
    if manifest.get('scenario_sha256'):
        check(digest(provenance / 'scenario.json') == manifest['scenario_sha256'], 'Scenario hash mismatch')
    for name, expected in manifest['source_sha256'].items():
        check(digest(saved(name)) == expected, f'Archived runtime source hash mismatch: {name}')
    check(digest(saved('src/orb_stream.cpp')) == manifest['orb_stream_source_sha256'], 'Stereo adapter source changed')
    runtime = Path(os.environ.get('CMPE249_RUNTIME_ROOT', '/opt/cmpe249'))
    check(digest(runtime / 'build/localization/orb_stream') == manifest['orb_stream_binary_sha256'], 'Stereo adapter binary changed')
    config = manifest['config']
    recorded = config.get('record_video', True)
    comparison_path = 'comparison.json' if recorded else 'evaluation/comparison.json'
    comparison = json.loads((directory / comparison_path).read_text())
    camera = config['camera']
    video_metadata = {}
    for arm in ['ground_truth', 'orb_slam3']:
        trial = directory / arm
        summary = json.loads((trial / 'summary.json').read_text())
        if recorded:
            check(summary == comparison[arm], f'{arm}: comparison summary mismatch')
        else:
            check(comparison['trials'][arm]['outcome'] == summary['outcome'], f'{arm}: evaluated outcome mismatch')
        with (trial / 'telemetry.csv').open() as handle:
            rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
        check(rows and len(rows) == summary['frames'], f'{arm}: missing or inconsistent telemetry')
        for previous, current in zip(rows, rows[1:]):
            if manifest.get('kind') == 'live':
                check(current['frame'] > previous['frame'] and current['time_s'] > previous['time_s'], f'{arm}: nonmonotonic live sample')
                continue
            check(current['frame'] - previous['frame'] == 1, f'{arm}: skipped simulator frame')
            check(abs(current['time_s'] - previous['time_s'] - config['fixed_delta_seconds']) < 1e-5, f'{arm}: incorrect simulation cadence')
        check(math.isclose(rows[-1]['time_s'], summary['sim_seconds'], abs_tol=1e-7), f'{arm}: inconsistent duration')
        availability = sum(r['localization_valid'] for r in rows) / len(rows)
        check(math.isclose(availability, summary['tracking_availability']), f'{arm}: incorrect tracking availability')
        for field in ['cross_track_m', 'position_error_m', 'heading_error_deg']:
            values = [r[field] for r in rows if math.isfinite(r[field])]
            if values:
                rmse = math.sqrt(sum(v*v for v in values) / len(values))
                check(math.isclose(rmse, summary[field]['rmse'], rel_tol=1e-10, abs_tol=1e-10), f'{arm}: incorrect {field} RMSE')
            else:
                check(summary[field] is None, f'{arm}: undefined error must remain null')
        for row in rows:
            if row['localization_valid']:
                check(row['tracking_state'] == 2 and row['map_reset'] == 0, f'{arm}: invalid tracking state used as a pose')
        physics = json.loads((trial / 'physics.json').read_text())
        check(physics['max_steer_deg'][:2] == [config['controller']['max_steer_deg']]*2, f'{arm}: steering calibration mismatch')
        if recorded:
            video_metadata[arm] = video_info(trial / 'drive.mp4', camera['width'], camera['height'])
        if 'expected_weather' in manifest:
            actual = json.loads((trial / 'weather.json').read_text())
            check(actual == manifest['expected_weather'], f'{arm}: actual weather differs from requested condition')
    for name in ['weather.json', 'physics.json', 'camera_attributes.json']:
        if (directory / 'ground_truth' / name).exists():
            a = json.loads((directory / 'ground_truth' / name).read_text())
            b = json.loads((directory / 'orb_slam3' / name).read_text())
            if name == 'physics.json':
                # Wheel positions are returned in world coordinates; compare physical settings.
                a.pop('wheel_positions_cm', None)
                b.pop('wheel_positions_cm', None)
            check(a == b, f'Pair settings differ: {name}')
    if recorded:
        video_metadata['comparison'] = video_info(directory / 'comparison.mp4', 2*camera['width'], camera['height'])
        decoded = subprocess.run(['ffmpeg', '-v', 'error', '-i', str(directory / 'comparison.mp4'), '-f', 'null', '-'], capture_output=True, text=True)
        check(decoded.returncode == 0 and not decoded.stderr.strip(), f'Comparison video decoding failed: {decoded.stderr}')
    else:
        check(not any(directory.rglob('*.mp4')), 'Unexpected recording in telemetry-only run')
    result = {'status': 'passed', 'checks': ['source/config/route/binary hashes', 'telemetry cadence and summary consistency',
        'tracking validity and steering calibration', 'video dimensions and full comparison decode' if recorded else 'telemetry-only output'], 'videos': video_metadata}
    (directory / 'verification.json').write_text(json.dumps(result, indent=2) + '\n')
    print(f'CARLA pair audit passed: {directory}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    verify(parser.parse_args().directory)
