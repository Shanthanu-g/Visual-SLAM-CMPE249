"""Integration diagnostic: retain an all-black stereo input as a failed track.

This is a synthetic software check, not a KITTI or CARLA experiment.
"""
import csv
import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess

from PIL import Image

from evaluate_kitti import evaluate


def main():
    project = Path(__file__).resolve().parents[1]
    runtime = Path(os.environ.get("CMPE249_RUNTIME_ROOT", "/opt/cmpe249"))
    identifier = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    directory = project / "results" / "checks" / f"no-features-{identifier}"
    directory.mkdir(parents=True)
    Image.new("L", (1226, 370), color=0).save(directory / "black.png")
    shutil.copyfile(project / "data/manifests/kitti07-smoke.yaml", directory / "settings.yaml")
    with (directory / "input.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("frame_id", "timestamp_s", "left_path", "right_path"))
        for index in range(3):
            writer.writerow((index, index * 0.1, "black.png", "black.png"))
    with (directory / "runner.log").open("w") as stream:
        subprocess.run([str(runtime / "build/localization/stereo_runner"),
            str(runtime / "third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt"),
            str(directory / "settings.yaml"), str(directory / "input.csv"),
            str(directory / "run")], stdout=stream, stderr=subprocess.STDOUT, check=True)
    # Identity poses support the evaluation interface only; no trajectory error
    # can be defined because the estimator must return zero valid poses.
    (directory / "reference.txt").write_text("1 0 0 0 0 1 0 0 0 0 1 0\n" * 3)
    (directory / "times.txt").write_text("0\n0.1\n0.2\n")
    result = evaluate(directory / "run", directory / "reference.txt", directory / "times.txt",
                      "Synthetic integration diagnostic: no image features")
    summary = json.loads((directory / "run/run.json").read_text())
    if summary["processed_frames"] != 3 or result["valid_frames"] != 0 or result["online_ate_initial_pose_m"] is not None:
        raise AssertionError("All-black input was not retained correctly as a failed track")
    print(f"All-feature-loss integration check passed: {directory}")


if __name__ == "__main__":
    main()
