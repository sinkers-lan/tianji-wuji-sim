"""Isaac Sim backend for Tianji arms and Wuji Hand 2.2, in native joint order."""

import numpy as np


_FINGER_JOINTS = (
    "thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip",
    *(f"{finger}_{joint}" for finger in ("index_finger", "middle_finger", "ring_finger", "pinky")
      for joint in ("mcp_flex", "mcp_abd", "pip", "dip")),
)
JOINT_GROUPS = {
    "left_arm": tuple(f"Joint{i}_L" for i in range(1, 8)),
    "left_hand": tuple(f"l_{joint}" for joint in _FINGER_JOINTS),
    "right_arm": tuple(f"Joint{i}_R" for i in range(1, 8)),
    "right_hand": tuple(f"r_{joint}" for joint in _FINGER_JOINTS),
}
CAMERAS = {
    "stereo_right": ("/Workspace/Environment/HeadRGB", (720, 1280)),
    "cam_left_wrist": ("/Workspace/Robot/Link7_L/WristRGB", (480, 640)),
    "cam_right_wrist": ("/Workspace/Robot/Link7_R/WristRGB", (480, 640)),
}


class IsaacBackend:
    """Expose joint groups in degrees for arms, radians for hands. PhysX uses radians."""

    def __init__(self, robot, capture, advance):
        names = list(robot.shared_metatype.dof_names)
        expected = {name for group in JOINT_GROUPS.values() for name in group}
        if (robot.count != 1 or robot.max_dofs != 54 or len(names) != 54 or set(names) != expected):
            raise ValueError(f"Expected one 54-DoF Tianji/Wuji 2.2 articulation. "
                             f"Missing {sorted(expected - set(names))}, unexpected {sorted(set(names) - expected)}")
        self._cols = {key: [names.index(name) for name in group] for key, group in JOINT_GROUPS.items()}
        self._robot = robot
        self._capture = capture
        self._advance = advance
        self._actors = np.array([0], dtype=np.int32)
        self._buffer = robot.get_dof_position_targets().copy()
        self.targets = self._read(self._buffer)
        self.limits = self._read(robot.get_dof_limits(), limits=True)

    def _read(self, tensor, *, limits=False):
        values = np.asarray(tensor, dtype=np.float64)
        shape = (1, 54, 2) if limits else (1, 54)
        if values.shape != shape or not np.isfinite(values).all():
            raise ValueError(f"Expected finite PhysX joint data of shape {shape}")
        if limits and np.any(values[0, :, 0] > values[0, :, 1]):
            raise ValueError("Reversed PhysX joint limits")
        return {key: np.rad2deg(values[0, cols]) if key.endswith("_arm") else values[0, cols]
                for key, cols in self._cols.items()}

    def current(self):
        return self._read(self._robot.get_dof_positions())

    def images(self):
        return self._capture()

    def write(self, command, dt):
        if set(command) != self._cols.keys() or not np.isfinite(dt) or dt <= 0:
            raise ValueError("Expected four joint groups and a positive simulation step")
        for key, cols in self._cols.items():
            angles = np.asarray(command[key], dtype=np.float64)
            if angles.shape != (len(cols),) or not np.isfinite(angles).all():
                raise ValueError(f"Expected {len(cols)} finite joint targets for {key}")
            self._buffer[0, cols] = np.deg2rad(angles) if key.endswith("_arm") else angles
        self._robot.set_dof_position_targets(self._buffer, self._actors)
        self._advance(dt)
