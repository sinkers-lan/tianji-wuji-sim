"""Reference-velocity and damping unit checks; no Isaac Sim installation needed."""

import ast
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from pi05_pd import TargetVelocityEstimator, clear_arm_velocity_targets


class PublicPDTests(unittest.TestCase):
    def test_damping_units(self):
        source = ast.parse((ROOT / "pi05_graph_controller.py").read_text())
        function = next(n for n in source.body if isinstance(n, ast.FunctionDef)
                        and n.name == "pd_damping")
        scope = {"np": np}
        exec(compile(ast.Module(body=[function], type_ignores=[]), "pd_damping", "exec"), scope)
        kd = scope["pd_damping"](np.array([.3]), np.array([108.]), np.array([180.]))
        # At 1 deg/s speed error, the documented multiplier produces 1.17 N m.
        np.testing.assert_allclose(kd * np.deg2rad(1), [1.17])

    def test_initial_hold_has_no_velocity_spike(self):
        initial = np.array([1.4, -2., .1])
        estimator = TargetVelocityEstimator(initial, 1 / 30)
        for _ in range(5):
            np.testing.assert_array_equal(estimator.update(initial, 1 / 30), 0)

    def test_filtered_copy_does_not_modify_sent_position(self):
        estimator = TargetVelocityEstimator(np.zeros(7), 1 / 30)
        target = np.full(7, .01)
        original = target.copy()
        velocity = estimator.update(target, 1 / 30)
        np.testing.assert_array_equal(target, original)
        self.assertTrue(np.all((velocity > 0) & (velocity < .3)))

    def test_constant_velocity_then_stop(self):
        dt = 1 / 30
        estimator = TargetVelocityEstimator([0.], dt)
        for tick in range(1, 41):
            velocity = estimator.update([.2 * tick * dt], dt)
        np.testing.assert_allclose(velocity, [.2], atol=1e-10)
        for _ in range(30):
            velocity = estimator.update([.2 * 40 * dt], dt)
        np.testing.assert_allclose(velocity, 0, atol=1e-10)

    def test_simulation_interval_controls_derivative(self):
        estimator = TargetVelocityEstimator([0.], .1)
        # The wall clock is never an input to the estimator.
        result = estimator.update([1.], .1)
        np.testing.assert_allclose(result, [(1 - np.exp(-1)) / .1])

    def test_reject_invalid_inputs(self):
        estimator = TargetVelocityEstimator([0.], .1)
        for dt in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                estimator.update([1.], dt)
        with self.assertRaises(ValueError):
            estimator.update([float("nan")], .1)

    def test_rollout_cleanup_only_clears_requested_axes(self):
        class Robot:
            value = np.array([[1., 2., 3.]])
            def get_dof_velocity_targets(self):
                return self.value
            def set_dof_velocity_targets(self, value, actors):
                self.value = value
        robot = Robot()
        clear_arm_velocity_targets(robot, [0], [0, 2])
        np.testing.assert_array_equal(robot.value, [[0, 2, 0]])


if __name__ == "__main__":
    unittest.main()
