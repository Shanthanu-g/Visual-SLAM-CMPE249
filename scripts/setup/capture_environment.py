"""Record the environment actually used to build and run the experiment."""
import argparse
import datetime
import json
import os
from pathlib import Path
import platform
import subprocess


def command(*args):
    result = subprocess.run(args, text=True, capture_output=True, check=False)
    return {"exit_code": result.returncode, "stdout": result.stdout.strip(), "stderr": result.stderr.strip()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime-root", type=Path, default=Path("/opt/cmpe249"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = {
        "captured_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "platform": platform.platform(), "python": platform.python_version(),
        "logical_cpus": os.cpu_count(), "cpu": command("lscpu"),
        "memory": command("free", "-b"), "compiler": command("g++", "--version"),
        "cmake": command("cmake", "--version"), "opencv": command("pkg-config", "--modversion", "opencv4"),
        "dependencies": {},
    }
    for name in ("ORB_SLAM3", "Pangolin"):
        source = args.runtime_root / "third_party" / name
        result["dependencies"][name] = {
            "commit": command("git", "-C", str(source), "rev-parse", "HEAD"),
            "changes": command("git", "-C", str(source), "diff", "--stat"),
        }
    result["compile_flags"] = {}
    for relative in (
        "third_party/Pangolin/build/src/CMakeFiles/pangolin.dir/flags.make",
        "third_party/ORB_SLAM3/build/CMakeFiles/ORB_SLAM3.dir/flags.make",
        "third_party/ORB_SLAM3/Thirdparty/g2o/build/CMakeFiles/g2o.dir/flags.make",
        "third_party/ORB_SLAM3/build/Thirdparty/g2o/CMakeFiles/g2o.dir/flags.make",
    ):
        flags_path = args.runtime_root / relative
        if flags_path.exists():
            result["compile_flags"][relative] = flags_path.read_text()
    gpu_tool = Path("/usr/lib/wsl/lib/nvidia-smi")
    if gpu_tool.exists():
        result["gpu"] = command(str(gpu_tool), "--query-gpu=name,memory.total,driver_version", "--format=csv,noheader")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
