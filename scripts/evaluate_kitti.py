"""Evaluate a recorded stereo run without rescaling its metric trajectory."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from evo import EvoException
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface


def statistics(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return None
    if not np.isfinite(values).all():
        raise ValueError("Nonfinite metric values")
    return {"count": len(values), "rmse": float(np.sqrt(np.mean(values ** 2))),
            "mean": float(np.mean(values)), "median": float(np.median(values)),
            "p95": float(np.percentile(values, 95)), "max": float(np.max(values))}


def initial_pose_alignment(reference, estimate):
    aligned = copy.deepcopy(estimate)
    aligned.transform(reference.poses_se3[0] @ np.linalg.inv(estimate.poses_se3[0]))
    return aligned


def relative_pose_errors(reference_poses, estimated_poses, source_ids, delta_frames):
    """Use exact source-frame offsets so tracking gaps cannot become shorter pairs."""
    positions = {int(source_id): index for index, source_id in enumerate(source_ids)}
    translation, rotation_deg = [], []
    for index, source_id in enumerate(source_ids):
        other = positions.get(int(source_id) + delta_frames)
        if other is None:
            continue
        reference_relative = np.linalg.inv(reference_poses[index]) @ reference_poses[other]
        estimate_relative = np.linalg.inv(estimated_poses[index]) @ estimated_poses[other]
        error = np.linalg.inv(reference_relative) @ estimate_relative
        translation.append(np.linalg.norm(error[:3, 3]))
        rotation_deg.append(np.degrees(np.arccos(np.clip((np.trace(error[:3, :3]) - 1) / 2, -1, 1))))
    return np.asarray(translation), np.asarray(rotation_deg)


def ape(reference, estimate):
    measure = metrics.APE(metrics.PoseRelation.translation_part)
    measure.process_data((reference, estimate))
    return measure.error


def load_reference(poses_path, times_path):
    poses = np.atleast_2d(np.loadtxt(poses_path))
    times = np.atleast_1d(np.loadtxt(times_path))
    if poses.shape != (len(times), 12) or not np.isfinite(poses).all():
        raise ValueError("KITTI ground-truth pose count must match timestamps, with 12 finite values per pose")
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Ground-truth timestamps must be finite and strictly increasing")
    transforms = np.tile(np.eye(4), (len(times), 1, 1))
    transforms[:, :3, :] = poses.reshape(-1, 3, 4)
    return PoseTrajectory3D(poses_se3=transforms, timestamps=times)


def evaluate(run_dir, ground_truth, timestamps, label):
    run = json.loads((run_dir / "run.json").read_text())
    frames = np.atleast_1d(np.genfromtxt(run_dir / "frames.csv", delimiter=",", names=True))
    valid = frames["valid_pose"].astype(bool)
    if len(frames) != run["processed_frames"] or int(valid.sum()) != run["valid_frames"]:
        raise ValueError("Run summary and per-frame log disagree")
    if np.any(np.diff(frames["timestamp_s"]) <= 0):
        raise ValueError("Frame log timestamps must be strictly increasing")
    reference_all = load_reference(ground_truth, timestamps)
    if not np.any(valid):
        result = {"label": label, "run_status": run["status"], "expected_frames": run["expected_frames"],
                  "processed_frames": len(frames), "valid_frames": 0, "tracking_availability": 0.0,
                  "online_ate_initial_pose_m": None, "optimized_ate_se3_m": None,
                  "rpe": None, "initialization_delay_s": None,
                  "tracking_ms": statistics(frames["tracking_ms"]),
                  "metric_status": "no_valid_online_poses; trajectory errors are undefined"}
        figure, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)
        axes[0].step(frames["timestamp_s"], frames["tracking_state"], where="post")
        axes[0].set_yticks(np.unique(frames["tracking_state"]))
        axes[0].set(xlabel="Source time (s)", ylabel="Tracking state", title="No valid online poses")
        axes[1].plot(frames["timestamp_s"], frames["tracking_ms"])
        axes[1].set(xlabel="Source time (s)", ylabel="Tracking time (ms)")
        figure.suptitle(label)
        figure.savefig(run_dir / "overview.png", dpi=160)
        plt.close(figure)
        (run_dir / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        return result
    estimate = file_interface.read_tum_trajectory_file(str(run_dir / "trajectory_online.tum"))
    reference, estimate = sync.associate_trajectories(reference_all, estimate, max_diff=1e-4)
    if estimate.num_poses != int(valid.sum()):
        raise ValueError("Not all valid online poses matched ground truth")
    anchored = initial_pose_alignment(reference, estimate)
    online_errors = ape(reference, anchored)
    result = {
        "label": label, "run_status": run["status"], "expected_frames": run["expected_frames"],
        "processed_frames": len(frames), "valid_frames": int(valid.sum()),
        "tracking_availability": float(valid.sum() / run["expected_frames"]),
        "tracking_loss_events_after_tracking": int(np.sum(valid[:-1] & ~valid[1:])),
        "tracking_ms": statistics(frames["tracking_ms"]),
        "tracking_only_fps": run["tracking_only_fps"],
        "execution_fps_excluding_startup_and_shutdown": float(len(frames) / run["execution_s_excluding_initialization_and_shutdown"]),
        "online_ate_initial_pose_m": statistics(online_errors),
        "alignment_policy": {"online": "one rigid transform from the first matched full pose; evaluation only",
                             "optimized": "one full-trajectory rigid SE(3) fit; evaluation only", "scale_correction": False},
        "rpe": {},
    }
    intervals = np.diff(reference_all.timestamps)
    source_ids = np.searchsorted(reference_all.timestamps, reference.timestamps)
    for delta in (1, 10):
        translation, rotation = relative_pose_errors(reference.poses_se3, estimate.poses_se3, source_ids, delta)
        result["rpe"][f"{delta}_source_frames"] = {"nominal_delta_s": float(delta * np.median(intervals)),
            "translation_m": statistics(translation), "rotation_deg": statistics(rotation)}
    longest, streak = 0, 0
    for is_valid in valid:
        streak = 0 if is_valid else streak + 1
        longest = max(longest, streak)
    result["longest_invalid_streak_frames"] = longest
    result["initialization_delay_s"] = float(frames["timestamp_s"][valid][0] - frames["timestamp_s"][0])
    try:
        optimized_all = file_interface.read_tum_trajectory_file(str(run_dir / "trajectory_optimized.tum"))
        optimized_ref, optimized = sync.associate_trajectories(reference_all, optimized_all, max_diff=1e-4)
        optimized.align(optimized_ref, correct_scale=False)
        result["optimized_ate_se3_m"] = statistics(ape(optimized_ref, optimized))
        result["optimized_matched_poses"] = optimized.num_poses
    except EvoException as error:
        result["optimized_ate_se3_m"] = None
        result["optimized_metric_status"] = str(error)
    result["input_hashes_sha256"] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                                     for path in (ground_truth, timestamps, run_dir / "frames.csv", run_dir / "trajectory_online.tum")}
    # Camera optical coordinates: KITTI's horizontal plane is approximately x-z.
    figure, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    axes[0, 0].plot(reference.positions_xyz[:, 0], reference.positions_xyz[:, 2], label="Ground truth", linewidth=2)
    axes[0, 0].plot(anchored.positions_xyz[:, 0], anchored.positions_xyz[:, 2], label="Online, initial pose aligned")
    axes[0, 0].set(xlabel="Camera-world x (m)", ylabel="Camera-world z (m)", title="Trajectory")
    axes[0, 0].axis("equal")
    axes[0, 0].legend(fontsize=8)
    axes[0, 1].plot(reference.timestamps, online_errors)
    axes[0, 1].set(xlabel="Source time (s)", ylabel="Position error (m)", title="Online position error")
    axes[1, 0].step(frames["timestamp_s"], frames["tracking_state"], where="post")
    axes[1, 0].set_yticks(np.unique(frames["tracking_state"]))
    axes[1, 0].set(xlabel="Source time (s)", ylabel="Tracking state", title="ORB-SLAM3 state (OK = 2)")
    axes[1, 1].plot(frames["timestamp_s"], frames["tracking_ms"])
    axes[1, 1].set(xlabel="Source time (s)", ylabel="TrackStereo call time (ms)", title="Tracking time; excludes image decode")
    for axis in axes.flat:
        axis.grid(alpha=0.25)
    figure.suptitle(label)
    figure.savefig(run_dir / "overview.png", dpi=160)
    plt.close(figure)
    (run_dir / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    file_interface.write_tum_trajectory_file(str(run_dir / "ground_truth_matched.tum"), reference)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--ground-truth", type=Path, required=True)
    parser.add_argument("--timestamps", type=Path, required=True)
    parser.add_argument("--label", default="KITTI stereo baseline")
    args = parser.parse_args()
    print(json.dumps(evaluate(args.run_dir, args.ground_truth, args.timestamps, args.label), indent=2))


if __name__ == "__main__":
    main()
