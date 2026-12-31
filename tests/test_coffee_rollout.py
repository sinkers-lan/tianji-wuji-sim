"""Offline rollout timing and units. No Isaac Sim or hardware is required."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from coffee_action_replay import ARMS, RIGHT_HAND, apply_hand_profile, read_rollout
from coffee_rollout_compare import measurements, sample, stats


class OfflineRollout(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        self.names = list(reversed(ARMS + RIGHT_HAND + ["l_" + name[2:] for name in RIGHT_HAND]))
        self.hand = dict(mode="mit_v2", preset="Stiffer", percent=90,
                         kp=list(range(1, 21)), kd=[0.02] * 20, effort_limit_nm=[0.45] * 20)
        (self.path / "hand_control.json").write_text(json.dumps(dict(right=self.hand)))
        (self.path / "session.json").write_text(json.dumps(dict(side="right")))
        with (self.path / "hardware.jsonl").open("w") as f:
            for i, t in enumerate((1.0, 1.013, 1.042)):
                state = dict(sdk_seq=10 + i // 2, received_monotonic_s=t - .001,
                             effort_nm=[i * .01] * 20)
                row = dict(start=t, command=dict(right_arm=[90] * 7, right_hand=[.1 * i] * 20),
                           feedback=dict(right_arm=[-90] * 7, right_hand=[-.2] * 20),
                           hand_telemetry=dict(right_hand=dict(state=state)))
                print(json.dumps(row), file=f)

    def test_command_time_and_units(self):
        initial = np.full(54, .3, dtype=np.float32)
        q0, _, rows, t, target = read_rollout(self.path, self.names, initial, 120)
        np.testing.assert_array_equal(rows, [0, 0, 1, 1, 1, 1, 2, 2])
        self.assertTrue(np.all(t[rows] <= np.arange(len(rows)) / 120))
        np.testing.assert_allclose(q0[self.names.index("Joint4_R")], -np.pi / 2)
        np.testing.assert_allclose(target[:, self.names.index("Joint4_R")], np.pi / 2)
        np.testing.assert_allclose(target[:, self.names.index("r_pinky_pip")], rows * .1)
        np.testing.assert_allclose(target[:, self.names.index("l_thumb_ip")], .3)

    def test_late_last_command(self):
        log = self.path / "hardware.jsonl"
        lines = log.read_text().splitlines()
        lines[-1] = json.dumps({**json.loads(lines[-1]), "start": 1.065})
        log.write_text("\n".join(lines))
        _, _, rows, _, _ = read_rollout(self.path, self.names, np.zeros(54), 120)
        self.assertEqual(rows[7], 1)
        self.assertEqual(rows[8], 2)

    def test_gains_and_limits_by_name(self):
        class Fake:
            def __init__(self):
                self.fields = {k: np.ones((1, 54)) for k in ("stiffnesses", "dampings", "max_forces")}

            def __getattr__(self, method):
                op, _, key = method.split("_", 2)
                if op == "get":
                    return lambda: self.fields[key]
                return lambda values, actor: self.fields.__setitem__(key, values)

        robot = Fake()
        apply_hand_profile(robot, self.names, None, self.hand)
        self.assertEqual(robot.fields["stiffnesses"][0, self.names.index("r_pinky_dip")], 20)
        self.assertAlmostEqual(robot.fields["max_forces"][0, self.names.index("r_thumb_ip")], .45)
        self.assertEqual(robot.fields["max_forces"][0, self.names.index("Joint1_R")], 1)

    def test_feedback_receipt_and_projection(self):
        t, effort, angle = measurements(self.path)
        np.testing.assert_allclose(t, [-.001, .041])
        data = dict(substep_time=np.array([.01, .03, .05]),
                    projected_nm=np.array([[.01], [.03], [.05]]))
        np.testing.assert_allclose(sample(t[1:], data, [0], "projected_nm"), [[.041]])
        with self.assertRaises(ValueError):
            sample(t, data, [0], "projected_nm")
        groups = dict(sdk=dict(torque=effort, angle=angle),
                      scene=dict(torque=effort+.1, angle=angle, drive=effort),
                      recorded=dict(torque=effort-.02, angle=angle, drive=effort))
        result = list(stats(t, groups, 0., 1.))
        self.assertEqual(len(result), 21)
        self.assertEqual(result[0]["samples"], 1)
        self.assertAlmostEqual(result[0]["recorded_rmse_nm"], .02)
        self.assertAlmostEqual(result[0]["scene_rmse_nm"], .1)


if __name__ == "__main__":
    unittest.main()
