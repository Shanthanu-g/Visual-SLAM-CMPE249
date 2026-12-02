"""Save code, configuration, and binary identities alongside a measured run."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    code_files = [project / name for name in ("CMakeLists.txt", "dependencies.lock.json", "requirements.lock.txt")]
    for directory in ("src", "scripts", "tests"):
        code_files.extend(path for path in (project / directory).rglob("*") if path.suffix in (".cpp", ".py", ".sh"))
    revision = subprocess.run(["git", "-C", str(project), "rev-parse", "HEAD"], capture_output=True, text=True, check=True)
    status = subprocess.run(["git", "-C", str(project), "status", "--porcelain"], capture_output=True, text=True, check=True)
    result = {
        "captured_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "base_git_revision": revision.stdout.strip(), "working_tree_status": status.stdout,
        "code_sha256": {str(path.relative_to(project)): sha256(path) for path in sorted(code_files)},
        "manifest": {"path": str(args.manifest), "sha256": sha256(args.manifest),
                     "image_paths_relative_to": str(args.manifest.resolve().parent)},
        "settings": {"path": str(args.settings), "sha256": sha256(args.settings)},
        "binary": {"path": str(args.binary), "sha256": sha256(args.binary)},
    }
    (args.run_dir / "provenance.json").write_text(json.dumps(result, indent=2) + "\n")
    (args.run_dir / "input_manifest.csv").write_bytes(args.manifest.read_bytes())


if __name__ == "__main__":
    main()
