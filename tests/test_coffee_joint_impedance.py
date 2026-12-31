"""Offline tests of the dual-arm torque adapter. No Isaac Sim or vendor code."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from coffee_joint_impedance import RightImpedance, DualArmImpedance


class FakeRobot:
    def __init__(self):
        self.fields = {key: np.arange(1, 55, dtype=np.float32)[None, :] + i
                       for i, key in enumerate(("stiffnesses", "dampings", "max_forces"))}
        self.fields["velocity_targets"] = np.zeros((1, 54), dtype=np.float32)

    def __getattr__(self, method):
        op, _, key = method.split("_", 2)
        if op == "get":
            return lambda: self.fields[key].copy()
        return lambda values, actor: self.fields.__setitem__(key, values.copy())


class OfflineImpedance(unittest.TestCase):
    def setUp(self):
        self.indices = [42, 1, 22, 53, 5, 31, 9]
        self.calls = []
        self.modes = []
        self.gravity = np.array([3., -2., 4., 9., -3., 0., .5])
        self.spring = np.arange(7) + .5
        self.damping = np.arange(7) * -.1
        self.wall = np.array([0., 0., 0., 0., 0., .25, -.75])
        self.module = SimpleNamespace(
            JointForce=self.make_force,
            TOOLS=((1.037,) + (0.,) * 9, (.987,) + (0.,) * 9),
            IMP_K=(2., 2., 2., 1.6, 1., 1., 1.),
            IMP_D=(.3, .3, .3, .2, .2, .2, .2))

    def make_force(self, arm=0, *, pd=False, feedforward=False):
        self.modes.append((arm, pd, feedforward))
        return SimpleNamespace(step=self.force_step)

    def force_step(self, q, qd, qref, *, tool, **kwargs):
        self.calls.append((q, qd, qref, tool))
        joint = self.spring + self.damping
        base = self.wall - .1 * np.clip(qd, -10., 10.)
        torque = self.gravity + joint + base
        return dict(torque=torque.tolist(), gravity=self.gravity.tolist(),
                    joint=joint.tolist(), default=base.tolist(),
                    spring=self.spring.tolist(), damping=self.damping.tolist())

    def test_only_right_arm_drive_is_replaced(self):
        for implicit in (True, False):
            with self.subTest(implicit_friction=implicit):
                robot = FakeRobot()
                original = {key: v.copy() for key, v in robot.fields.items()}
                ctrl = RightImpedance(self.module, self.indices, implicit_friction=implicit)
                ctrl.install(robot, np.array([0], dtype=np.int32))
                other = np.delete(np.arange(54), self.indices)
                for key, values in original.items():
                    np.testing.assert_array_equal(robot.fields[key][:, other], values[:, other])
                np.testing.assert_array_equal(robot.fields["stiffnesses"][0, self.indices], 0.)
                np.testing.assert_allclose(robot.fields["dampings"][0, self.indices],
                                           .1 * 180 / np.pi if implicit else 0.)
                if implicit:
                    np.testing.assert_allclose(robot.fields["max_forces"][0, self.indices], 1.)

    def test_joint_order_units_and_torque_composition(self):
        angles = np.array([12., -30., 8., -42., 4., 5., 6.])
        velocity = np.array([-35., -10., -3., 0., 7., 10., 24.])
        target = angles + np.arange(1, 8)
        friction = np.array([1., 1., .3, 0., -.7, -1., -1.])
        q, qd, qref = np.full((3, 54), 1.23)
        for values, deg in zip((q, qd, qref), (angles, velocity, target)):
            values[self.indices] = np.deg2rad(deg)
        expected = self.gravity + self.spring + self.damping + self.wall
        for implicit in (True, False):
            with self.subTest(implicit_friction=implicit):
                ctrl = RightImpedance(self.module, self.indices, implicit_friction=implicit)
                ctrl.install(FakeRobot(), np.array([0], dtype=np.int32))
                torque = ctrl.step(q, qd, qref)
                self.assertEqual(torque.shape, (7,))
                np.testing.assert_allclose(torque, expected if implicit else expected + friction,
                                           atol=1e-6)
                q_seen, v_seen, ref_seen, tool = self.calls[-1]
                np.testing.assert_allclose(q_seen, angles)
                np.testing.assert_allclose(v_seen, velocity)
                np.testing.assert_allclose(ref_seen, target)
                np.testing.assert_array_equal(tool, self.module.TOOLS[1])
                ctrl.step(q, qd, qref)
                log = ctrl.outputs()
                self.assertEqual(log["arm_control"], "joint_impedance")
                self.assertEqual(log["implicit_friction"], implicit)
                self.assertEqual(log["arm_torque_nm"].shape, (2, 7))
                np.testing.assert_allclose(log["arm_torque_nm"][0], expected + friction, atol=1e-6)
                np.testing.assert_allclose(log["arm_external_nm"][0], torque)
        self.assertEqual(self.modes, [(1, False, False)] * 2)
        self.assertEqual(len(self.calls), 4)

    def test_nonzero_drive_target_would_bias_friction(self):
        robot = FakeRobot()
        robot.fields["velocity_targets"][0, self.indices[2]] = .2
        ctrl = RightImpedance(self.module, self.indices)
        with self.assertRaises(ValueError):
            ctrl.install(robot, np.array([0], dtype=np.int32))

    def test_dual_play_follows_live_targets_without_controlling_fingers(self):
        names = [f"Joint{i}_{side}" for side in "LR" for i in range(1, 8)]
        names += [f"finger_{i}" for i in range(40)]
        np.random.default_rng(8).shuffle(names)
        robot = FakeRobot()
        robot.shared_metatype = SimpleNamespace(dof_names=names)
        for field in ("velocities", "positions", "position_targets"):
            robot.fields[field] = np.zeros((1, 54), dtype=np.float32)
        payloads = ((.783, 13.574, 4.605, 99.013), (.987, 17.32, 6.692, 66.9))
        control = DualArmImpedance(self.module, robot, payloads)
        self.assertEqual(self.modes, [(0, False, False), (1, False, False)])
        control.apply()
        targets = robot.fields["position_targets"]
        targets[0, [names.index("Joint1_L"), names.index("Joint1_R")]] = np.deg2rad([2, -2])
        control.apply()
        for i, arm in enumerate(control.arms):
            self.assertIsNone(arm.history)
            self.assertEqual(arm.tool[:4], payloads[i])
            np.testing.assert_allclose(self.calls[2+i][2], [2*(-1)**i, 0, 0, 0, 0, 0, 0])
            np.testing.assert_allclose(robot.fields["actuation_forces"][0, arm.cols],
                                       self.gravity + self.spring + self.damping + self.wall)
        fingers = [i for i, name in enumerate(names) if name.startswith("finger_")]
        np.testing.assert_array_equal(robot.fields["actuation_forces"][0, fingers], 0.)


if __name__ == "__main__":
    unittest.main()
