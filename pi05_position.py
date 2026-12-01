"""Replay-calibrated command timing for the Tianji right-arm position profile."""

import numpy as np


# Additional delay over the scene's PhysX drive, fitted against the position
# recording layer0_20261027_094119_944519 at 100% speed and acceleration.
# J2 had too little motion to fit, so its delay uses the median of the other axes.
COMMAND_DELAY_MS = (16, 24, 26, 22, 42, 44, 18)


class PositionTracker:
    """Delay each axis in simulation ticks and interpolate fractional ticks."""

    def __init__(self, initial_position, hz):
        ticks = np.asarray(COMMAND_DELAY_MS) * (hz / 1000)
        self.whole_ticks = np.floor(ticks).astype(int)
        self.fraction = ticks - self.whole_ticks
        self.axes = np.arange(len(ticks))
        self.history = np.repeat(
            np.asarray(initial_position)[None, :], int(self.whole_ticks.max()) + 2, axis=0
        )
        self.cursor = 0

    def apply(self, position):
        self.history[self.cursor] = position
        newer = (self.cursor - self.whole_ticks) % len(self.history)
        older = (newer - 1) % len(self.history)
        self.cursor = (self.cursor + 1) % len(self.history)
        return (
            self.history[newer, self.axes] * (1 - self.fraction)
            + self.history[older, self.axes] * self.fraction
        )
