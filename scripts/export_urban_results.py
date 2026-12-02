"""Export the urban paired telemetry and tabulate failures using Python's standard library."""
import argparse
import csv
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED


ORDER = ('clear', 'night', 'rain', 'fog', 'night_rain', 'night_fog', 'rain_fog', 'storm',
         'storm-repeat', 'blackout_short', 'blackout_long')
FILES = ('telemetry.csv', 'summary.json', 'weather.json', 'storm.json', 'traffic.json',
         'orb.log', 'physics.json', 'camera_attributes.json', 'initial_anchor.json', 'stereo.yaml',
         'initialization.json', 'localizer_numeric_abort.json')


def sustained(rows, predicate, duration):
    start = None
    for row in rows:
        if predicate(row):
            if start is None:
                start = row['time_s']
            if row['time_s'] - start + 1e-6 >= duration:
                return start
        else:
            start = None
    return None


def read_arm(pair, name):
    path = pair / name
    summary = json.loads((path / 'summary.json').read_text())
    with (path / 'telemetry.csv').open() as handle:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
    assert summary['frames'] == len(rows) and summary['outcome'] != 'infrastructure_error', path
    return summary, rows


def export(root, out):
    out.mkdir(exist_ok=True, parents=True)
    records = []
    with ZipFile(out / 'urban_evidence.zip', 'w', ZIP_DEFLATED) as bundle:
        for name in ORDER:
            pair = root / name
            manifest = json.loads((pair / 'manifest.json').read_text())
            config = manifest['config']
            assert not config['record_video'] and not list(pair.rglob('*.mp4'))
            manifest.pop('host', None)
            bundle.writestr(f'{name}/manifest.json', json.dumps(manifest, indent=2))
            gt, gt_rows = read_arm(pair, 'ground_truth')
            orb, rows = read_arm(pair, 'orb_slam3')
            assert gt['initialization']['success'] and orb['initialization']['success'], name
            for arm in ('ground_truth', 'orb_slam3'):
                folder = pair / arm
                for filename in FILES:
                    src = folder / filename
                    if src.is_file():
                        bundle.write(src, f'{name}/{arm}/{filename}')
                if (folder/'storm.json').exists():
                    a = json.loads((folder/'storm.json').read_text())
                    assert abs(a['requested_at_sim_s']-25) < .051
            if (pair/'ground_truth/storm.json').exists():
                weather = [json.loads((pair/arm/'storm.json').read_text())['weather']
                           for arm in ('ground_truth','orb_slam3')]
                assert weather[0] == weather[1], name
            terminal = rows[-1]
            matched = min(gt_rows, key=lambda r: abs(r['time_s']-terminal['time_s']))
            onset = sustained(rows, lambda r: r['localization_valid'] and
                              (r['position_error_m'] > 1 or abs(r['heading_error_deg']) > 5), .25)
            invalid = next((r['time_s'] for r in rows if not r['localization_valid']), None)
            before = [r['position_error_m'] for r in rows if r['time_s'] < 25 and r['localization_valid']]
            records.append(dict(condition=name, gt=gt['outcome'], orb=orb['outcome'],
                gt_progress=100*gt['route_completion'], orb_progress=100*orb['route_completion'],
                end_s=terminal['time_s'], max_pose_m=orb['position_error_m']['max'],
                max_heading_deg=orb['heading_error_deg']['max'], valid_pct=100*orb['tracking_availability'],
                max_cte_m=orb['cross_track_m']['max'], end_cte_m=abs(terminal['cross_track_m']),
                gt_cte_at_orb_end_m=abs(matched['cross_track_m']), max_pose_before_25_m=max(before),
                end_pose_m=terminal['position_error_m'] if terminal['localization_valid'] else None,
                end_heading_deg=terminal['heading_error_deg'] if terminal['localization_valid'] else None,
                first_burst_s=onset, first_invalid_s=invalid, end_brake=terminal['brake'],
                collisions_orb=orb['collision_events'], collisions_gt=gt['collision_events'],
                numeric_abort=bool(orb.get('localizer_numeric_abort')),
                lane_markings_orb=orb['lane_invasion_events']))
    with (out/'urban_trials.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    return records


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('campaign', type=Path)
    p.add_argument('destination', type=Path)
    args = p.parse_args()
    for row in export(args.campaign, args.destination):
        print(f"{row['condition']:16} {row['gt']:14} {row['orb']:16} {row['orb_progress']:.1f}%")
