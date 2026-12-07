"""Source embedded as text in the USD Action Graph."""
import numpy as np
import omni.physics.core
import omni.physics.tensors as tensors
import omni.usd


def pd_damping(parameters, torque_max, velocity_max_deg):
    """Tianji README PD multiplier; return N m s/rad, not N m s/deg."""
    return 1.5 * (1 + parameters) * torque_max / np.deg2rad(velocity_max_deg)


def initialize(state, context):
    sim = tensors.create_simulation_view("numpy", stage_id=context.get_stage_id())
    art = sim.create_articulation_view("/Workspace/Robot/Base")
    if art.count != 1 or art.max_dofs != 54:
        return False
    joint_names = [f"Joint{i}_{side}" for side in "LR" for i in range(1, 8)]
    indices = [art.shared_metatype.dof_names.index(name) for name in joint_names]
    damping = art.get_dof_dampings().copy()
    damping[0, indices] = np.tile(pd_damping(
        state.parameters, state.torque_max, state.velocity_max_deg), 2)
    state.articulation_indices = np.array([0], dtype=np.int32)
    art.set_dof_dampings(damping, state.articulation_indices)
    state.sim = sim
    state.art = art
    state.arm_indices = indices
    state.efforts = np.zeros_like(art.get_gravity_compensation_forces())
    print("PI05_USD_CONTROL_ACTIVE profile=tianji_public_pd "
          f"damping_Nm_s_rad={damping[0, indices[:7]].tolist()}", flush=True)
    return True


def apply_control(state):
    if state.context.get_stage() != state.stage:
        return
    art = getattr(state, "art", None)
    if art is None or not art.check():
        if not initialize(state, state.context):
            return
        art = state.art
    inds = state.arm_indices
    state.efforts[0, inds] = art.get_gravity_compensation_forces()[0, inds]
    art.set_dof_actuation_forces(state.efforts, state.articulation_indices)


def compute(db):
    state = db.per_instance_state
    if getattr(state, "pre_step", None) is None:
        state.context = omni.usd.get_context()
        state.stage = state.context.get_stage()
        state.parameters = np.asarray(db.inputs.dampingParameters).copy()
        state.torque_max = np.asarray(db.inputs.torqueMax).copy()
        state.velocity_max_deg = np.asarray(db.inputs.velocityMaxDeg).copy()
        for values in (state.parameters, state.torque_max, state.velocity_max_deg):
            if values.shape != (7,) or not np.all(np.isfinite(values)):
                raise ValueError("PD parameters must be seven finite values")
        if (np.any(state.parameters < 0) or np.any(state.torque_max <= 0)
                or np.any(state.velocity_max_deg <= 0)):
            raise ValueError("Invalid PD damping multiplier, torque or velocity limit")
        state.physics = omni.physics.core.get_physics_simulation_interface()
        state.pre_step = state.physics.subscribe_physics_on_step_events(
            pre_step=True, order=0, on_update=lambda _dt, _context: apply_control(state)
        )
    return True


def cleanup(db):
    state = db.per_instance_state
    state.pre_step = None
    state.art = state.sim = None
