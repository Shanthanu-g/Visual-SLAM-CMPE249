"""Numerical and input-contract checks for measurements used in the report."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from evo.core import metrics
from evo.core.trajectory import PoseTrajectory3D
from evo.core.units import Unit

ROOT = Path(__file__).resolve().parents[1]


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


evaluation = load_script("evaluate_kitti")
preparation = load_script("prepare_kitti")


def poses(x):
    result = np.tile(np.eye(4), (len(x), 1, 1))
    result[:, 0, 3] = x
    return result


class MetricChecks(unittest.TestCase):
    def test_insufficient_optimized_poses_do_not_hide_partial_tracking_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "run.json").write_text(json.dumps({"status": "complete", "expected_frames": 2,
                "processed_frames": 2, "valid_frames": 1, "tracking_only_fps": 50,
                "execution_s_excluding_initialization_and_shutdown": 0.04}))
            (root / "frames.csv").write_text(
                "frame_id,timestamp_s,tracking_state,valid_pose,tracking_ms\n0,0,2,1,20\n1,0.1,3,0,20\n")
            (root / "trajectory_online.tum").write_text("0 0 0 0 0 0 0 1\n")
            (root / "trajectory_optimized.tum").write_text("0 0 0 0 0 0 0 1\n")
            np.savetxt(root / "ground-truth.txt", poses([0, 1])[:, :3, :].reshape(2, 12))
            (root / "times.txt").write_text("0\n0.1\n")
            result = evaluation.evaluate(root, root / "ground-truth.txt", root / "times.txt", "Unit test")
            self.assertEqual(result["tracking_availability"], 0.5)
            self.assertIsNone(result["optimized_ate_se3_m"])

    def test_total_tracking_failure_is_retained_with_undefined_trajectory_errors(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "run.json").write_text(json.dumps({"status": "complete", "expected_frames": 2,
                "processed_frames": 2, "valid_frames": 0}))
            (root / "frames.csv").write_text(
                "frame_id,timestamp_s,tracking_state,valid_pose,tracking_ms\n0,0,0,0,20\n1,0.1,1,0,20\n")
            np.savetxt(root / "ground-truth.txt", poses([0, 1])[:, :3, :].reshape(2, 12))
            (root / "times.txt").write_text("0\n0.1\n")
            result = evaluation.evaluate(root, root / "ground-truth.txt", root / "times.txt", "Unit test")
            self.assertEqual(result["tracking_availability"], 0)
            self.assertIsNone(result["online_ate_initial_pose_m"])
            self.assertIsNone(result["rpe"])
            self.assertTrue((root / "metrics.json").exists())

    def test_initial_alignment_removes_only_a_constant_rigid_transform(self):
        reference_poses = poses([0, 1, 2, 3])
        transform = np.eye(4)
        transform[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        transform[:3, 3] = [4, -2, 8]
        reference = PoseTrajectory3D(poses_se3=reference_poses, timestamps=np.arange(4))
        estimate = PoseTrajectory3D(poses_se3=transform @ reference_poses, timestamps=np.arange(4))
        aligned = evaluation.initial_pose_alignment(reference, estimate)
        np.testing.assert_allclose(evaluation.ape(reference, aligned), 0, atol=1e-10)

    def test_metric_scale_error_is_not_removed(self):
        reference = PoseTrajectory3D(poses_se3=poses([0, 1, 2, 3]), timestamps=np.arange(4))
        estimate = PoseTrajectory3D(poses_se3=poses([0, 2, 4, 6]), timestamps=np.arange(4))
        aligned = evaluation.initial_pose_alignment(reference, estimate)
        np.testing.assert_allclose(evaluation.ape(reference, aligned), [0, 1, 2, 3])

    def test_rpe_matches_evo_on_consecutive_frames(self):
        reference_poses, estimated_poses = poses([0, 1, 2, 3]), poses([0, 1.1, 2.2, 3.3])
        translation, rotation = evaluation.relative_pose_errors(reference_poses, estimated_poses, [0, 1, 2, 3], 1)
        reference = PoseTrajectory3D(poses_se3=reference_poses, timestamps=np.arange(4))
        estimate = PoseTrajectory3D(poses_se3=estimated_poses, timestamps=np.arange(4))
        measure = metrics.RPE(metrics.PoseRelation.translation_part, delta=1, delta_unit=Unit.frames, all_pairs=False)
        measure.process_data((reference, estimate))
        np.testing.assert_allclose(translation, measure.error, atol=1e-10)
        np.testing.assert_allclose(translation, 0.1, atol=1e-10)
        np.testing.assert_allclose(rotation, 0, atol=1e-10)

    def test_rpe_does_not_bridge_missing_source_frames(self):
        translation, _ = evaluation.relative_pose_errors(poses([0, 2, 3]), poses([0, 2.2, 3.3]), [0, 2, 3], 1)
        self.assertEqual(len(translation), 1)
        self.assertAlmostEqual(translation[0], 0.1)


class InputChecks(unittest.TestCase):
    def test_duplicate_timestamps_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "times.txt"
            path.write_text("0\n0.1\n0.1\n")
            with self.assertRaisesRegex(ValueError, "strictly increasing"):
                preparation.load_timestamps(path)

    def test_baseline_is_derived_in_metres(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calib.txt"
            path.write_text("P0: 700 0 600 0 0 700 180 0 0 0 1 0\nP1: 700 0 600 -350 0 700 180 0 0 0 1 0\n")
            self.assertAlmostEqual(preparation.load_calibration(path)["baseline_m"], 0.5)

    def test_reversed_camera_order_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calib.txt"
            path.write_text("P0: 700 0 600 0 0 700 180 0 0 0 1 0\nP1: 700 0 600 350 0 700 180 0 0 0 1 0\n")
            with self.assertRaisesRegex(ValueError, "baseline must be positive"):
                preparation.load_calibration(path)


if __name__ == "__main__":
    unittest.main()
