"""Produce paired-trial plots and a synchronized demonstration video."""
import csv
import json
from pathlib import Path
import subprocess
import matplotlib.pyplot as plt
import numpy as np


def report(output):
    output = Path(output)
    manifest = json.loads((output / 'manifest.json').read_text())
    scenario = manifest.get('scenario', {}).get('label', 'Daylight baseline')
    route = np.asarray(manifest['route']['points'])
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), constrained_layout=True)
    axes[0, 0].plot(route[:, 0], route[:, 1], 'k--', label='Reference route')
    results = {}
    durations = []
    for arm, color in [('ground_truth', 'tab:blue'), ('orb_slam3', 'tab:orange')]:
        directory = output / arm
        results[arm] = json.loads((directory / 'summary.json').read_text())
        with (directory / 'telemetry.csv').open() as handle:
            rows = list(csv.DictReader(handle))
        data = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
        durations.append(float(data['time_s'][-1]))
        label = arm.replace('_', ' ')
        axes[0, 0].plot(data['gt_x'], data['gt_y'], color=color, label=label)
        axes[0, 1].plot(data['time_s'], data['cross_track_m'], color=color, label=label)
        axes[1, 0].plot(data['time_s'], data['position_error_m'], color=color, label=label)
        axes[1, 1].plot(data['time_s'], 100 * data['completion'], color=color, label=label)
    axes[0, 0].set(xlabel='CARLA world x (m)', ylabel='CARLA world y (m)', title='Actual vehicle path (ground-truth scoring)')
    axes[0, 0].axis('equal')
    axes[0, 0].invert_yaxis()
    axes[0, 1].set(xlabel='Simulation time (s)', ylabel='Cross-track error (m)', title='Driving error')
    axes[1, 0].set(xlabel='Simulation time (s)', ylabel='ORB position error (m)', title='Online localization: initial anchor only')
    axes[1, 1].set(xlabel='Simulation time (s)', ylabel='Route completion (%)', title='Route progress')
    for ax in axes.flat:
        ax.grid(alpha=.25)
        ax.legend()
    live = manifest.get('kind') == 'live'
    timing = 'Live variable timestep' if live else 'Lockstep simulation'
    n_traffic = manifest.get('scenario', {}).get('traffic_vehicles', 0)
    fig.suptitle(f'{scenario}: fixed Pure Pursuit, same route\n{timing}; one paired trial, preliminary demo result')
    fig.savefig(output / 'comparison.png', dpi=160)
    plt.close(fig)
    results['limitations'] = [f'Single paired trial: {scenario}; {n_traffic} traffic vehicles, one observation per arm.',
        'Finish zone: remaining route arclength below 2 m and rear axle within 3 m of endpoint; reported percentage is measured route progress.',
        'Known starting pose and shared scalar speedometer; visual stereo supplies subsequent ORB poses.',
        manifest.get('timing', 'Lockstep simulation.'),
        'Lane departure uses a width corridor proxy; lane invasion sensor events are also reported.',
        'Vehicle friction is unchanged; rain is a visual-weather condition.',
        'The terminal frame is held after either drive stops. Initialization failure is retained as a failed SLAM drive.',
        'If the ground-truth controller fails, that condition cannot establish a localization-caused control failure.']
    (output / 'comparison.json').write_text(json.dumps(results, indent=2) + '\n')
    lines = ['| Localization for control | Outcome | Completion | CTE RMSE (m) | CTE max (m) | ORB availability |',
             '|---|---|---:|---:|---:|---:|']
    for arm in ['ground_truth', 'orb_slam3']:
        r = results[arm]
        rmse = f'{r["cross_track_m"]["rmse"]:.3f}' if r['cross_track_m'] else 'undefined'
        maximum_cte = f'{r["cross_track_m"]["max"]:.3f}' if r['cross_track_m'] else 'undefined'
        lines.append(f'| {arm} | {r["outcome"]} | {100*r["route_completion"]:.1f}% | {rmse} | {maximum_cte} | {100*r["tracking_availability"]:.1f}% |')
    (output / 'comparison.md').write_text('\n'.join(lines) + '\n\n' + '\n'.join(results['limitations']) + '\n')
    maximum = max(durations) + .4
    command = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y']
    for arm in ['ground_truth', 'orb_slam3']:
        command += ['-i', str(output / arm / 'drive.mp4')]
    command += ['-filter_complex', f'[0:v]tpad=stop_mode=clone:stop_duration={maximum}[a];[1:v]tpad=stop_mode=clone:stop_duration={maximum}[b];[a][b]hstack=inputs=2[v]',
                '-map', '[v]', '-t', str(maximum), '-c:v', 'libx264', '-crf', '23', '-pix_fmt', 'yuv420p', str(output / 'comparison.mp4')]
    process = subprocess.run(command, capture_output=True, text=True)
    if process.returncode:
        (output / 'comparison-video-error.log').write_text(process.stderr)
    print('\n'.join(lines), flush=True)
    from .analysis import write_pair_report
    write_pair_report(output)
