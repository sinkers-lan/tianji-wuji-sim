"""Playback entry point. The builder prepends tools/coffee_joint_impedance.py."""
import omni.physics.core
import omni.physics.tensors as tensors
import omni.timeline
import omni.usd


def reset_articulation(state):
    # Stop invalidates the PhysX view and both controllers' velocity histories.
    state.control = None
    state.sim = None


def apply_control(state):
    if state.context.get_stage() != state.stage or state.failed:
        return
    try:
        if state.control is None or not state.control.art.check():
            state.sim = tensors.create_simulation_view("numpy", stage_id=state.context.get_stage_id())
            art = state.sim.create_articulation_view("/Workspace/Robot/Base")
            if art.count != 1 or art.max_dofs != 54:
                raise RuntimeError("Expected one 54-DOF Tianji/Wuji articulation")
            state.control = DualArmImpedance(state.module, art, state.payloads)
            print("PI05_USD_CONTROL_ACTIVE profile=tianji_joint_impedance "
                  f"arms=LR payload_kg={[c.tool[0] for c in state.control.arms]}", flush=True)
        state.control.apply()
    except Exception:
        state.failed = True
        state.timeline.pause()
        raise


def compute(db):
    state = db.per_instance_state
    if not hasattr(state, "context"):
        state.context = omni.usd.get_context()
        state.stage = state.context.get_stage()
        state.timeline = omni.timeline.get_timeline_interface()
        state.failed = False
        reset_articulation(state)
        try:
            if not db.inputs.jointImpedance:
                raise ValueError("Expected the joint impedance scene")
            state.payloads = (tuple(db.inputs.leftPayload), tuple(db.inputs.rightPayload))
            state.module = installed_joint_force()
        except Exception as exc:
            state.failed = True
            db.log_error(f"Tianji joint impedance unavailable: {exc}. "
                         "Run tools/install_joint_force.py with the trusted section 03 source, then reopen.")
        if not state.failed:
            state.on_stop = state.timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
                int(omni.timeline.TimelineEventType.STOP), lambda event: reset_articulation(state)
            )
            state.physics = omni.physics.core.get_physics_simulation_interface()
            state.pre_step = state.physics.subscribe_physics_on_step_events(
                pre_step=True, order=0, on_update=lambda dt, context: apply_control(state)
            )
    if state.failed and state.timeline.is_playing():
        state.timeline.pause()
    return not state.failed


def cleanup(db):
    state = db.per_instance_state
    state.pre_step = state.on_stop = None
    reset_articulation(state)
    if hasattr(state, "context"):
        del state.context
