import json
import copy
import math
from pathlib import Path
import unittest
from types import SimpleNamespace
import tempfile
import numpy as np
from carla_demo.geometry import InitialPoseAnchor, OPTICAL_TO_UE, Route
from carla_demo.controller import PurePursuit
from carla_demo.localization import OrbWorker, RESPONSE
from carla_demo.conditions import load_configuration, controller_gains_hash, build_weather


def pose(x, y, heading):
    c, s = math.cos(heading), math.sin(heading)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]])


class CarlaGeometryTests(unittest.TestCase):
    def test_optical_world_anchor_with_mount_and_arbitrary_map_origin(self):
        initial = pose(30, -20, .7)
        mount = pose(1.5, -.27, 0)
        mount[2, 3] = 1.8
        map_origin = pose(5, 2, -.5)
        anchor = InitialPoseAnchor(initial, mount)
        np.testing.assert_allclose(anchor.convert(map_origin), initial, atol=1e-10)
        for actual in [initial @ pose(5, 0, 0), initial @ pose(6, 3, math.pi/2), initial @ pose(2, -4, -.8)]:
            # Generate a right-handed optical map pose from the known UE motion.
            observed = map_origin @ OPTICAL_TO_UE.T @ np.linalg.inv(initial @ mount) @ actual @ mount @ OPTICAL_TO_UE
            np.testing.assert_allclose(anchor.convert(observed), actual, atol=1e-10)

    def test_project_signed_lateral_distance_and_endpoints(self):
        route = Route([[0, 0], [10, 0], [20, 0]])
        self.assertAlmostEqual(route.project([5, 2])[1], 2)
        self.assertAlmostEqual(route.project([5, -2])[1], -2)
        self.assertAlmostEqual(route.project([-1.4, 0])[1], 0)
        np.testing.assert_allclose(route.at(13), [13, 0])

    def test_controller_carla_right_turn_sign_and_fixed_config(self):
        cfg = json.loads((Path(__file__).resolve().parents[1] / 'configs/carla_demo.json').read_text())['controller']
        straight = PurePursuit(Route([[0, 0], [10, 0], [20, 0]]), cfg)
        self.assertAlmostEqual(straight.command(pose(3, 0, 0), 3, .05)['steer'], 0)
        right = PurePursuit(Route([[0, 0], [4, 0], [8, 4], [8, 10]]), cfg)
        self.assertGreater(right.command(pose(5, 0, 0), 3, .05)['steer'], 0)
        a = PurePursuit(straight.route, cfg).command(pose(3, .4, .1), 2.8, .05)
        b = PurePursuit(straight.route, cfg).command(pose(3, .4, .1), 2.8, .05)
        self.assertEqual(a, b)


class ConditionTests(unittest.TestCase):
    def test_only_weather_or_speed_changes_across_conditions(self):
        root = Path(__file__).resolve().parents[1]
        base = load_configuration(root / 'configs/carla_demo.json')
        for name in ['rain', 'low_light', 'higher_speed']:
            condition = load_configuration(root / 'configs/carla_demo.json', root / f'configs/scenarios/{name}.json')
            self.assertEqual(controller_gains_hash(condition), controller_gains_hash(base))
            self.assertEqual(condition['camera'], base['camera'])
            self.assertEqual(condition['vehicle'], base['vehicle'])
            a, b = copy.deepcopy(condition), copy.deepcopy(base)
            a.pop('scenario'); b.pop('scenario')
            a['controller']['speed_mps'] = b['controller']['speed_mps']
            self.assertEqual(a, b)

    def test_scenario_cannot_retune_controller(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.json'
            path.write_text(json.dumps({'id': 'bad', 'controller': {'lookahead_m': 8}}))
            with self.assertRaisesRegex(ValueError, 'cannot override'):
                load_configuration(root / 'configs/carla_demo.json', path)

    def test_weather_preset_is_not_mutated_between_experiments(self):
        class Weather:
            def __init__(self):
                self.precipitation = 0.
                self.sun_altitude_angle = 75.
        Weather.ClearNoon = Weather()
        fake = SimpleNamespace(WeatherParameters=Weather)
        rain = build_weather({'scenario': {'weather_overrides': {'precipitation': 80.}}}, fake)
        clear = build_weather({'scenario': {'weather_overrides': {}}}, fake)
        self.assertEqual(rain.precipitation, 80.)
        self.assertEqual(clear.precipitation, 0.)
        self.assertEqual(Weather.ClearNoon.precipitation, 0.)


class FragmentedSocket:
    def __init__(self, response):
        self.response = bytearray(response)

    def sendall(self, data):
        pass

    def recv(self, count):
        result = bytes(self.response[:min(count, 13)])
        del self.response[:len(result)]
        return result


class LocalizationSafetyTests(unittest.TestCase):
    def setUp(self):
        self.worker = OrbWorker.__new__(OrbWorker)
        self.worker.anchor = InitialPoseAnchor(np.eye(4), np.eye(4))
        self.worker.first_map = None

    def update(self, frame, state, map_id, matrix=None):
        matrix = np.eye(4) if matrix is None else matrix
        self.worker.socket = FragmentedSocket(RESPONSE.pack(b'POSE', frame, state, map_id, 12., *matrix.ravel()))
        image = SimpleNamespace(frame=frame, timestamp=frame*.05, width=64, height=64, raw_data=bytes(64*64*4))
        return self.worker.update(image, image)

    def test_map_reset_cannot_silently_reanchor_or_return_a_control_pose(self):
        self.assertTrue(self.update(1, 2, 7)['valid'])
        reset = self.update(2, 2, 8)
        self.assertTrue(reset['map_reset'])
        self.assertFalse(reset['valid'])
        self.assertIsNone(reset['pose'])
        self.assertIsNone(self.update(3, 2, 8)['pose'])
        self.assertEqual(self.worker.first_map, 7)

    def test_tracking_loss_does_not_return_the_last_valid_pose(self):
        self.assertTrue(self.update(1, 2, 7)['valid'])
        lost = self.update(2, 3, 7)
        self.assertFalse(lost['valid'])
        self.assertIsNone(lost['pose'])

    def test_nonfinite_pose_is_invalid_even_when_tracking_reports_ok(self):
        matrix = np.eye(4)
        matrix[0, 3] = np.nan
        result = self.update(1, 2, 7, matrix)
        self.assertFalse(result['valid'])
        self.assertIsNone(result['pose'])
        self.assertIsNone(self.worker.first_map)

    def test_mismatched_stereo_frames_are_rejected_before_tracking(self):
        left = SimpleNamespace(frame=1, timestamp=.05)
        right = SimpleNamespace(frame=2, timestamp=.1)
        with self.assertRaisesRegex(ValueError, 'not synchronized'):
            self.worker.update(left, right)


if __name__ == '__main__':
    unittest.main()
