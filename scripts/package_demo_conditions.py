"""Create demo tables, plots, event summaries, and a chaptered video from saved runs."""
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import subprocess

import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def episodes(rows, predicate, minimum=0.):
    if not rows:
        return []
    dt = rows[1]['time_s'] - rows[0]['time_s'] if len(rows) > 1 else .05
    result, start = [], None
    for index in range(len(rows) + 1):
        active = index < len(rows) and predicate(rows[index])
        if active and start is None:
            start = index
        if start is not None and not active:
            selected = rows[start:index]
            duration = selected[-1]['time_s'] - selected[0]['time_s'] + dt
            if duration + 1e-7 >= minimum:
                end = selected[-1]['time_s']
                future = [r for r in rows[index:] if r['time_s'] <= end + 2.]
                result.append({'start_s': selected[0]['time_s'], 'end_s': end, 'duration_s': duration,
                    'peak_cross_track_m': max(abs(r['cross_track_m']) for r in selected),
                    'peak_cross_track_next_2s_m': max([abs(r['cross_track_m']) for r in future], default=None),
                    'followup_available_s': min(2., max(0., rows[-1]['time_s'] - end))})
            start = None
    return result


def number(value, digits=3):
    return 'undefined' if value is None else f'{value:.{digits}f}'


def package(output, baseline):
    output, baseline = Path(output), Path(baseline)
    runs = [('baseline', baseline), *[(name, output / name) for name in ['rain', 'low_light', 'higher_speed']]]
    table, events, paired = [], {}, []
    reference = json.loads((baseline / 'manifest.json').read_text())
    reference_gains = {k: v for k, v in reference['config']['controller'].items() if k != 'speed_mps'}
    for condition, directory in runs:
        manifest = json.loads((directory / 'manifest.json').read_text())
        gains = {k: v for k, v in manifest['config']['controller'].items() if k != 'speed_mps'}
        if gains != reference_gains or manifest['source_sha256']['src/carla_demo/controller.py'] != reference['source_sha256']['src/carla_demo/controller.py']:
            raise RuntimeError(f'{condition}: controller differs from frozen baseline')
        if manifest['route_sha256'] != reference['route_sha256'] or manifest['config']['camera'] != reference['config']['camera']:
            raise RuntimeError(f'{condition}: route or camera differs from baseline')
        comparison = json.loads((directory / 'comparison.json').read_text())
        gt_ok = comparison['ground_truth']['outcome'] == 'completed'
        slam_ok = comparison['orb_slam3']['outcome'] == 'completed'
        interpretation = 'both_completed' if gt_ok and slam_ok else ('slam_failed_with_completed_reference' if gt_ok else 'reference_failed_controller_condition_limit')
        paired.append({'condition': condition, 'directory': str(directory), 'interpretation': interpretation,
                       'scenario': manifest.get('scenario'), 'comparison': comparison})
        for arm in ['ground_truth', 'orb_slam3']:
            summary = comparison[arm]
            with (directory / arm / 'telemetry.csv').open() as handle:
                rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
            metric = lambda key, stat: summary[key][stat] if summary.get(key) else None
            bursts = episodes(rows, lambda r: bool(r['localization_valid']) and
                              (r['position_error_m'] > 1. or abs(r['heading_error_deg']) > 5.), .25)
            missing = episodes(rows, lambda r: not r['localization_valid'])
            events[f'{condition}/{arm}'] = {'error_bursts': bursts, 'unavailable_pose_episodes': missing,
                                          'terminal_outcome': summary['outcome'], 'terminal_time_s': summary['sim_seconds']}
            row = {'condition': condition, 'control_localization': arm, 'outcome': summary['outcome'],
                'route_progress_percent': 100*summary['route_completion'], 'cross_track_rmse_m': metric('cross_track_m', 'rmse'),
                'cross_track_max_m': metric('cross_track_m', 'max'), 'orb_availability_percent': 100*summary['tracking_availability'],
                'orb_position_rmse_m': metric('position_error_m', 'rmse'), 'orb_heading_rmse_deg': metric('heading_error_deg', 'rmse'),
                'speed_target_mps': manifest['config']['controller']['speed_mps'], 'speed_mean_mps': metric('speed_mps', 'mean'),
                'speed_max_mps': metric('speed_mps', 'max'), 'sim_seconds': summary['sim_seconds'],
                'tracking_mean_ms': metric('tracking_ms', 'mean'), 'tracking_p95_ms': metric('tracking_ms', 'p95'),
                'error_burst_count': len(bursts), 'unavailable_episode_count': len(missing),
                'collisions': summary['collision_events'], 'lane_invasion_events': summary['lane_invasion_events'],
                'pair_interpretation': interpretation, 'run_directory': str(directory)}
            table.append(row)
    with (output / 'demo_numbers.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    (output / 'demo_numbers.json').write_text(json.dumps(table, indent=2, allow_nan=False) + '\n')
    (output / 'event_analysis.json').write_text(json.dumps({'thresholds': {'position_m': 1., 'heading_deg': 5., 'minimum_burst_s': .25},
        'note': 'ORB error is shadow-estimator diagnostics in the ground-truth arm. Post-burst association is not proof of causation.',
        'runs': events}, indent=2, allow_nan=False) + '\n')
    (output / 'experiment_results.json').write_text(json.dumps(paired, indent=2, allow_nan=False) + '\n')
    lines = ['# December 3 CARLA demo results', '', 'One paired trial per condition; preliminary demo evidence. Controller gains, route, camera rig, and vehicle physics are fixed. Only the weather or speed target changes.', '',
        '| Condition | Control source | Outcome | Route progress | CTE RMSE (m) | CTE max (m) | ORB availability |',
        '|---|---|---|---:|---:|---:|---:|']
    for r in table:
        lines.append(f'| {r["condition"]} | {r["control_localization"]} | {r["outcome"]} | {r["route_progress_percent"]:.1f}% | {number(r["cross_track_rmse_m"])} | {number(r["cross_track_max_m"])} | {r["orb_availability_percent"]:.1f}% |')
    lines += ['', '## Comparison videos', '']
    for condition, directory in runs:
        relative = Path(__import__('os').path.relpath(directory / 'comparison.mp4', output)).as_posix()
        lines.append(f'- [{condition}]({relative})')
    lines += ['', '## Interpretation and limits', '',
        '- Completion means reaching the fixed finish zone: less than 2 m remaining arclength and rear axle within 3 m of the endpoint. Route progress remains the measured percentage.',
        '- A failed ground-truth reference establishes a controller/condition limitation; it cannot support a claim that localization caused the failure.',
        '- Initialization failure is preserved. Undefined localization error is reported as undefined, never zero. A ground-truth shadow estimator that cannot initialize while stationary is not reanchored while moving.',
        '- Both arms use one initial pose and a shared scalar speedometer. The simulator runs in lockstep; measured runtime is not imposed as control latency.',
        '- Rain changes rendered appearance; no tire-friction or vehicle-physics change is applied. CARLA reference: https://carla.readthedocs.io/en/0.9.15/python_api/#carla.WeatherParameters',
        '- Auto exposure remains at the same camera defaults; actual camera/weather parameters are saved per trial. Low light uses a -10 degree sun altitude; no extra headlights are enabled.',
        '- Lane departure is a sustained vehicle-width corridor proxy. Lane-invasion sensor events are reported separately.',
        '- A terminal video frame is held when that arm stops. Short failed runs may show small CTE; interpret it alongside outcome and progress.',
        '- Error bursts use >1 m position or >5 degrees heading error lasting at least 0.25 s. Event summaries include the available next 2 s of CTE; this is descriptive association.',
        '- These are single-pair measurements, not repeatability statistics or final report results.', '']
    (output / 'DEMO_RESULTS.md').write_text('\n'.join(lines))
    overview(output, table)
    montage(output, runs, table)
    for name in ['package_demo_conditions.py', 'run_demo_conditions.py', 'verify_carla_bundle.py']:
        destination = output / 'analysis_provenance' / name
        destination.parent.mkdir(exist_ok=True)
        shutil.copyfile(Path(__file__).parent / name, destination)
    (output / 'package.json').write_text(json.dumps({'created_utc': datetime.now(timezone.utc).isoformat(),
        'status': 'complete', 'runs': [str(p) for _, p in runs], 'controller_matches_baseline': True}, indent=2) + '\n')
    print(f'\nDemo package: {output}\n' + '\n'.join(lines[4:14]), flush=True)


def overview(output, rows):
    conditions = ['baseline', 'rain', 'low_light', 'higher_speed']
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    for ax, metric, label in zip(axes.flat, ['cross_track_rmse_m', 'route_progress_percent', 'orb_availability_percent', 'orb_position_rmse_m'],
                               ['Cross-track RMSE (m)', 'Measured route progress (%)', 'Usable ORB pose availability (%)', 'ORB diagnostic position RMSE (m)']):
        for arm, color, offset in [('ground_truth', 'tab:blue', -.18), ('orb_slam3', 'tab:orange', .18)]:
            selected = [next(r for r in rows if r['condition'] == c and r['control_localization'] == arm) for c in conditions]
            values = [r[metric] if r[metric] is not None else np.nan for r in selected]
            bars = ax.bar(np.arange(4)+offset, values, .34, color=color, label=arm.replace('_', ' '))
            for bar, row in zip(bars, selected):
                if row['outcome'] != 'completed':
                    bar.set_hatch('///')
        ax.set_xticks(range(4), ['Daylight', 'Rain', 'Low light', '6 m/s target'])
        ax.set_ylabel(label)
        ax.grid(axis='y', alpha=.25)
        ax.legend(fontsize=8)
    fig.suptitle('December 3 demo: same Pure Pursuit gains; one pair per condition\nHatched bars indicate failed drives; inspect outcome and progress together')
    fig.savefig(output / 'demo_overview.png', dpi=160)
    plt.close(fig)


def montage(output, runs, rows):
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 36)
    small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 28)
    command = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y']
    for condition, directory in runs:
        selected = [r for r in rows if r['condition'] == condition]
        card = Image.new('RGB', (1920, 540), (18, 24, 34))
        draw = ImageDraw.Draw(card)
        draw.text((60, 55), f'{condition.upper()} | SAME FIXED PURE PURSUIT CONTROLLER', fill='white', font=font)
        draw.text((60, 130), f'Target speed {selected[0]["speed_target_mps"]:.1f} m/s | 105 m Town02 route | one paired trial', fill='white', font=small)
        for index, row in enumerate(selected):
            text = f'{row["control_localization"]}: {row["outcome"]} | progress {row["route_progress_percent"]:.1f}% | CTE RMSE {number(row["cross_track_rmse_m"])} m'
            draw.text((60, 210 + index*65), text, fill='white', font=small)
        draw.text((60, 400), 'LEFT: ground-truth control    RIGHT: ORB-SLAM3 control', fill='white', font=small)
        draw.text((60, 450), 'Lockstep simulation. Terminal frames held after stopping. Preliminary demo results.', fill='white', font=small)
        card_path = output / f'{condition}-title.png'
        card.save(card_path)
        command += ['-loop', '1', '-framerate', '5', '-t', '2', '-i', str(card_path), '-i', str(directory / 'comparison.mp4')]
    count = 2*len(runs)
    filters = ';'.join(f'[{i}:v]fps=5,format=yuv420p,setsar=1,setpts=PTS-STARTPTS[v{i}]' for i in range(count))
    filters += ';' + ''.join(f'[v{i}]' for i in range(count)) + f'concat=n={count}:v=1:a=0[out]'
    command += ['-filter_complex_threads', '1', '-filter_complex', filters, '-map', '[out]', '-c:v', 'libx264', '-threads', '2', '-crf', '23', '-pix_fmt', 'yuv420p', str(output / 'DEC03_DEMO.mp4')]
    subprocess.run(command, check=True)
    subprocess.run(['ffmpeg', '-v', 'error', '-i', str(output / 'DEC03_DEMO.mp4'), '-f', 'null', '-'], check=True)
