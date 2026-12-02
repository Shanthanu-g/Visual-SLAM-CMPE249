"""Run the three requested demo conditions serially and package their actual results."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

PROJECT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--baseline', type=Path, default=PROJECT / 'results/carla/20261201T020831Z')
    parser.add_argument('--host')
    parser.add_argument('--package-only', action='store_true')
    args = parser.parse_args()
    output = args.output or PROJECT / 'results/demo_dec03' / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    if not args.package_only:
        output.mkdir(parents=True, exist_ok=False)
        campaign = {'created_utc': datetime.now(timezone.utc).isoformat(), 'baseline': str(args.baseline),
                    'order': ['rain', 'low_light', 'higher_speed'], 'runs': []}
        for condition in campaign['order']:
            command = [sys.executable, '-u', '-m', 'carla_demo.run', 'pair', '--scenario',
                       str(PROJECT / f'configs/scenarios/{condition}.json'), '--output', str(output / condition)]
            if args.host:
                command += ['--host', args.host]
            print(f'\n=== {condition} ===', flush=True)
            entry = {'condition': condition, 'command': command, 'status': 'running'}
            campaign['runs'].append(entry)
            (output / 'campaign.json').write_text(json.dumps(campaign, indent=2) + '\n')
            with (output / f'{condition}-runner.log').open('w') as log:
                process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
                for line in process.stdout:
                    print(line, end='', flush=True)
                    log.write(line)
                status = process.wait()
            entry.update(exit_code=status, status='recorded' if status == 0 else 'infrastructure_error')
            (output / 'campaign.json').write_text(json.dumps(campaign, indent=2) + '\n')
            if status:
                raise RuntimeError(f'{condition}: runner failed; all partial results preserved in {output}')
            audit = subprocess.run([sys.executable, str(PROJECT / 'scripts/verify_carla_bundle.py'), str(output / condition)])
            entry['audit_exit_code'] = audit.returncode
            (output / 'campaign.json').write_text(json.dumps(campaign, indent=2) + '\n')
            if audit.returncode:
                raise RuntimeError(f'{condition}: saved-result audit failed; inspect before further collection')
    from package_demo_conditions import package
    package(output, args.baseline)


if __name__ == '__main__':
    main()
