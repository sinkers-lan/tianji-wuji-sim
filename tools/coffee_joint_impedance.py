"""M6S JointForce adapter shared by the USD controller and coffee replay."""
from pathlib import Path
import hashlib
import importlib
import sys

import numpy as np

FORCE_MODULES = ("modal", "dynamics", "joint_law", "post_joint", "default_damp", "joint_force")
FORCE_DIGEST = "044a8b3175d95035001c45f24e81819c31e7b23c89ced3d0aecb28f6545ed153"
FORCE_HOME = Path.home() / ".local/share/tianji-wuji-sim/joint-force-v1"


def verify_joint_force(sources):
    # Do not import an arbitrary implementation from a downloaded USD directory.
    digest = hashlib.sha256(bytes([0]).join(sources[name] for name in FORCE_MODULES))
    if digest.hexdigest() != FORCE_DIGEST:
        raise ValueError("Unexpected section 03 source version, check the offline JointForce files")


def installed_joint_force():
    verify_joint_force({n: (FORCE_HOME / (n + ".py")).read_bytes() for n in FORCE_MODULES})
    return load_joint_force(FORCE_HOME)


def load_joint_force(directory):
    """Load a trusted copy of section 03, which uses flat sibling imports."""
    root = Path(directory).resolve(strict=True)
    modules = FORCE_MODULES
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


class ArmImpedance:
    """One controller instance for one physics rollout, JointPIDCtlType=0."""

    def __init__(self, module, indices, implicit_friction=True, *, arm=1, payload=None, record=True):
        self.cols = np.asarray(indices, dtype=int)
        if arm not in (0, 1) or self.cols.shape != (7,) or len(set(self.cols)) != 7 or min(self.cols) < 0:
            raise ValueError("Expected one arm and 7 distinct DOF indices")
        self.module = module
        self.arm = arm
        self.model = module.JointForce(arm=arm, pd=False, feedforward=False)
        self.tool = module.TOOLS[arm]
        if payload is not None:
            if np.shape(payload) != (4,) or not np.isfinite(payload).all() or payload[0] <= 0:
                raise ValueError("Expected tool mass (kg) and XYZ centre of mass (mm)")
            self.tool = tuple(map(float, payload)) + tuple(self.tool[4:])
        self.implicit = implicit_friction
        self.history = {k: [] for k in ("torque", "gravity", "default", "joint", "spring", "damping",
                                        "external", "q", "qd", "qref")} if record else None

    def install(self, robot, actor):
        # Leave the hand and the other arm untouched. For the implicit variant use
        # a force drive only for -0.1*clip(v_deg_s,-10,10), with target speed 0.
        if not np.allclose(robot.get_dof_velocity_targets()[0, self.cols], 0):
            raise ValueError("Joint impedance requires zero drive target speed")
        settings = dict(stiffnesses=0., dampings=0.)
        if self.implicit:
            settings.update(dampings=0.1 * 180 / np.pi, max_forces=1.)
        for key, value in settings.items():
            get = getattr(robot, "get_dof_" + key)
            data = get().copy()
            data[0, self.cols] = value
            getattr(robot, "set_dof_" + key)(data, actor)
            if not np.allclose(get(), data):
                raise RuntimeError(f"Failed to configure arm {self.arm} {key}")

    def step(self, q, qd, ref):
        # The measured state is sampled before advancing physics. Do not feed
        # recorded feedback here: it is reserved for initialization and scoring.
        x, v, u = (np.rad2deg(np.asarray(a, dtype=np.float64)[self.cols]) for a in (q, qd, ref))
        out = self.model.step(x.tolist(), v.tolist(), u.tolist(), tool=self.tool)
        torque = np.asarray(out["torque"], dtype=float)
        if torque.shape != (7,) or not np.isfinite(torque).all():
            raise ValueError("Invalid M6S output torque")
        external = torque + .1 * np.clip(v, -10., 10.) if self.implicit else torque
        if self.history is None:
            return external
        row = dict(out, external=external, q=x, qd=v, qref=u)
        for key, values in self.history.items():
            values.append(np.asarray(row[key], dtype=float).copy())
        return external

    def outputs(self):
        if self.history is None:
            raise RuntimeError("Recording is disabled")
        data = dict(arm_control="joint_impedance", arm_id=self.arm, arm_tool=self.tool,
                    arm_K=self.module.IMP_K, arm_D=self.module.IMP_D,
                    arm_reference="hold_hardware_commands", implicit_friction=self.implicit)
        for key, values in self.history.items():
            unit = {"q": "deg", "qd": "deg_s", "qref": "deg"}.get(key, "nm")
            data[f"arm_{key}_{unit}"] = np.asarray(values)
        return data


# Existing right-arm replay callers retain their default arm and recording mode.
RightImpedance = ArmImpedance


class DualArmImpedance:
    """One independent controller per arm. The fingers retain their own drives."""

    def __init__(self, module, art, payloads, record=False):
        names = list(art.shared_metatype.dof_names)
        self.art = art
        self.actor = np.array([0], dtype=np.int32)
        self.arms = []
        for arm, side in enumerate("LR"):
            cols = [names.index(f"Joint{i}_{side}") for i in range(1, 8)]
            self.arms.append(ArmImpedance(module, cols, arm=arm, payload=payloads[arm], record=record))
        self.efforts = np.zeros_like(art.get_dof_positions())
        for controller in self.arms:
            controller.install(art, self.actor)

    def apply(self, targets=None):
        art = self.art
        q = art.get_dof_positions()[0]
        dq = art.get_dof_velocities()[0]
        if targets is None:
            targets = art.get_dof_position_targets()[0]
        for controller in self.arms:
            self.efforts[0, controller.cols] = controller.step(q, dq, targets)
        # Already includes gravity for both arms. No PhysX gravity feedforward.
        art.set_dof_actuation_forces(self.efforts, self.actor)
