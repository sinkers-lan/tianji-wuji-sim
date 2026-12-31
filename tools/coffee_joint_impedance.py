"""Right-arm adapter for the supplied M6S offline JointForce implementation."""
from pathlib import Path
import importlib
import sys

import numpy as np


def load_joint_force(directory):
    """Load a trusted copy of section 03, which uses flat sibling imports."""
    root = Path(directory).resolve(strict=True)
    modules = ("modal", "dynamics", "joint_law", "post_joint", "default_damp", "joint_force")
    for name in modules:
        if not (root / (name + ".py")).is_file():
            raise FileNotFoundError(root / (name + ".py"))
        existing = sys.modules.get(name)
        if existing is not None and getattr(existing, "__file__", None) != str(root / (name + ".py")):
            raise ImportError(f"Name conflict with section 03 module {name!r}")
    sys.path.insert(0, str(root))
    try:
        result = importlib.import_module("joint_force")
        for name in modules:
            if Path(sys.modules[name].__file__).resolve() != root / (name + ".py"):
                raise ImportError(f"Unexpected source of {name!r}")
        return result
    finally:
        sys.path.remove(str(root))


class RightImpedance:
    """One controller instance for one physics rollout, JointPIDCtlType=0."""

    def __init__(self, module, indices, implicit_friction=True):
        self.cols = np.asarray(indices, dtype=int)
        if self.cols.shape != (7,) or len(set(self.cols)) != 7 or min(self.cols) < 0:
            raise ValueError("Expected 7 distinct right-arm DOF indices")
        self.module = module
        self.model = module.JointForce(arm=1, pd=False, feedforward=False)
        self.tool = module.TOOLS[1]
        self.implicit = implicit_friction
        self.history = {k: [] for k in ("torque", "gravity", "default", "joint", "spring", "damping",
                                        "external", "q", "qd", "qref")}

    def install(self, robot, actor):
        # Leave all hand and left arm drives alone. For the implicit variant use
        # a force drive only for -0.1*clip(v_deg_s,-10,10), with target speed 0.
        if not np.allclose(robot.get_dof_velocity_targets()[0, self.cols], 0):
            raise ValueError("Right arm requires zero drive target speed")
        settings = dict(stiffnesses=0., dampings=0.)
        if self.implicit:
            settings.update(dampings=0.1 * 180 / np.pi, max_forces=1.)
        for key, value in settings.items():
            get = getattr(robot, "get_dof_" + key)
            data = get().copy()
            data[0, self.cols] = value
            getattr(robot, "set_dof_" + key)(data, actor)
            if not np.allclose(get(), data):
                raise RuntimeError(f"Failed to configure isolated right-arm {key}")

    def step(self, q, qd, ref):
        # The measured state is sampled before advancing physics. Do not feed
        # recorded feedback here: it is reserved for initialization and scoring.
        x, v, u = (np.rad2deg(np.asarray(a, dtype=np.float64)[self.cols]) for a in (q, qd, ref))
        out = self.model.step(x.tolist(), v.tolist(), u.tolist(), tool=self.tool)
        torque = np.asarray(out["torque"], dtype=float)
        if torque.shape != (7,) or not np.isfinite(torque).all():
            raise ValueError("Invalid M6S output torque")
        external = torque + .1 * np.clip(v, -10., 10.) if self.implicit else torque
        row = dict(out, external=external, q=x, qd=v, qref=u)
        for key, values in self.history.items():
            values.append(np.asarray(row[key], dtype=float).copy())
        return external

    def outputs(self):
        data = dict(arm_control="joint_impedance", arm_id=1, arm_tool=self.tool,
                    arm_K=self.module.IMP_K, arm_D=self.module.IMP_D,
                    arm_reference="hold_hardware_commands", implicit_friction=self.implicit)
        for key, values in self.history.items():
            unit = {"q": "deg", "qd": "deg_s", "qref": "deg"}.get(key, "nm")
            data[f"arm_{key}_{unit}"] = np.asarray(values)
        return data
