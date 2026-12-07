"""Estimate reference velocity from sent targets; this is not vendor firmware."""

import numpy as np


class TargetVelocityEstimator:
    """Low-pass a copy of the position target, then difference that copy.

    Position commands are never filtered by this class. Time is simulation time.
    The one-pole filter and its time constant are local implementation choices.
    """

    def __init__(self, initial_target, time_constant):
        if not np.isfinite(time_constant) or time_constant <= 0:
            raise ValueError("The velocity estimator time constant must be positive")
        self.filtered = np.asarray(initial_target, dtype=np.float64).copy()
        if not np.all(np.isfinite(self.filtered)):
            raise ValueError("The initial target must be finite")
        self.time_constant = float(time_constant)

    def update(self, sent_target, simulation_dt):
        target = np.asarray(sent_target, dtype=np.float64)
        if target.shape != self.filtered.shape or not np.all(np.isfinite(target)):
            raise ValueError("The sent target has an invalid shape or value")
        if not np.isfinite(simulation_dt) or simulation_dt <= 0:
            raise ValueError("The simulation interval must be positive")
        alpha = -np.expm1(-simulation_dt / self.time_constant)
        delta = alpha * (target - self.filtered)
        self.filtered += delta
        return delta / simulation_dt


def clear_arm_velocity_targets(robot, actors, arm_indices):
    """End a rollout with a static reference, even after an inference failure."""
    velocity = robot.get_dof_velocity_targets().copy()
    velocity[0, arm_indices] = 0
    robot.set_dof_velocity_targets(velocity, actors)
