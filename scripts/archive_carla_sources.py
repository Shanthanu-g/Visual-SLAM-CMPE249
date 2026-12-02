"""Preserve the exact source/configuration files associated with an existing run."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


def archive(directory):
    project = Path(__file__).resolve().parents[1]
    manifest = json.loads((directory / 'manifest.json').read_text())
    expected = dict(manifest['source_sha256'])
    expected['src/orb_stream.cpp'] = manifest['orb_stream_source_sha256']
    expected['configs/carla_demo.json'] = manifest['config_sha256']
    expected['configs/routes/town02_demo.json'] = manifest['route_sha256']
    for name, digest in expected.items():
        source = (project / name).resolve()
        source.relative_to(project)
        if hashlib.sha256(source.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'Source differs from original run; cannot archive it as original: {name}')
    for name in expected:
        destination = directory / 'provenance' / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(project / name, destination)
    print(f'Archived verified run sources: {directory}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    archive(parser.parse_args().directory)
