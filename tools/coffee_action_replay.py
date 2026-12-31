"""Physics-only replay of recorded coffee commands with Isaac Sim 6.

Run with Isaac Sim's python.sh. There is no SDK, ROS, policy or renderer.
The USD supplies the initial pose and force drives. Only the right side
has commands in this recording. Left-side drive targets stay at startup.
"""
import argparse
import json
import os
from pathlib import Path

import numpy as np


BASE = "/Workspace/Robot/Base"
PROPS = "/Workspace/CoffeeStation/Props/"
ARMS = [f"Joint{i}_{side}" for side in "LR" for i in range(1, 8)]
RIGHT_HAND = ["r_thumb_cmc_flex", "r_thumb_cmc_abd", "r_thumb_mcp", "r_thumb_ip"] + [
    f"r_{finger}_{joint}" for finger in ("index_finger", "middle_finger", "ring_finger", "pinky")
    for joint in ("mcp_flex", "mcp_abd", "pip", "dip")]


def read_rollout(path, names, initial, hz):
    """Map right-side hardware commands to physics step starts, retaining command timing."""
    session = json.loads((path / "session.json").read_text(encoding="utf-8"))
    hand = json.loads((path / "hand_control.json").read_text(encoding="utf-8"))["right"]
    if session.get("side") != "right" or hand["mode"] != "mit_v2":
        raise ValueError("Expected a right-hand MIT_V2 rollout")
    cols = [names.index(n) for n in ARMS[7:] + RIGHT_HAND]

    def radians(record):
        row = np.r_[np.deg2rad(record["right_arm"]), record["right_hand"]]
        if len(record["right_arm"]) != 7 or row.shape != (27,) or not np.isfinite(row).all():
            raise ValueError("Expected 7 arm angles in degrees and 20 finger angles in radians")
        return row

    stamps, commands = [], []
    pose = initial.copy()
    with (path / "hardware.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            rec = json.loads(line)
            if not commands:
                pose[cols] = radians(rec["feedback"])
            stamps.append(rec["start"])
            commands.append(radians(rec["command"]))
    stamps = np.asarray(stamps, dtype=np.float64)
    if stamps.size < 2 or not np.isfinite(stamps).all() or np.any(np.diff(stamps) <= 0):
        raise ValueError("Expected increasing hardware command times")
    stamps -= stamps[0]
    # Include a step that starts at or after the final command, even when it
    # arrives partway through the final physics step of a 30 Hz output frame.
    substeps = hz // 30
    steps = (int(np.ceil(stamps[-1] * hz)) // substeps + 1) * substeps
    rows = np.searchsorted(stamps, np.arange(steps) / hz, side="right") - 1
    target = np.broadcast_to(initial, (steps, len(names))).astype(np.float32, copy=True)
    target[:, cols] = np.asarray(commands)[rows]
    return pose, hand, rows, stamps, target


def apply_hand_profile(robot, names, actor, hand):
    """Use SDK readbacks in physical units. The recorded limits already include the preset percentage."""
    indices = [names.index(n) for n in RIGHT_HAND]
    for field, attr in (("kp", "stiffnesses"), ("kd", "dampings"), ("effort_limit_nm", "max_forces")):
        values = np.asarray(hand[field], dtype=np.float32)
        if values.shape != (20,) or not np.isfinite(values).all() or np.any(values < 0):
            raise ValueError(f"Invalid hand {field}")
        get = getattr(robot, f"get_dof_{attr}")
        data = get().copy()
        data[0, indices] = values
        getattr(robot, f"set_dof_{attr}")(data, actor)
        if not np.allclose(get()[0, indices], values):
            raise RuntimeError(f"PhysX did not apply hand {field}")


def read_commands(path, names, initial, source="action"):
    from coffee_trajectory import usd_name

    meta = json.loads(path.with_name("manifest.json").read_text(encoding="utf-8"))
    if not meta["joint_units"].lower().startswith("radians"):
        raise ValueError("Expected radians")
    if not meta["action_semantics"].startswith("published absolute right arm and right hand position commands"):
        raise ValueError("Requires absolute right arm and hand commands")
    if source not in ("action", "state", "arm-action"):
        raise ValueError("Unknown replay source")
    names = list(names)
    right = {n for n in names if n.startswith("r_") or n.endswith("_R")}
    commands = [usd_name(n) for n in meta["action_joint_names"]]
    if (len(names) != 54 or len(set(names)) != 54 or len(right) != 27
            or len(commands) != 27 or set(commands) != right or not set(ARMS) <= set(names)):
        raise ValueError("Joint names do not match the Wuji 2.2 recording")
    with np.load(path, allow_pickle=False) as data:
        rows = np.flatnonzero(data["valid_rows"])
        if not rows.size or np.any(np.diff(rows) != 1):
            raise ValueError("Expected one continuous run of valid samples")
        stamp = data["timestamp_ns"][rows]
        times = (stamp - stamp[0]) / 1e9
        if meta["fps"] != 30 or not np.allclose(times, np.arange(len(rows)) / 30, atol=1e-8, rtol=0):
            raise ValueError("Expected the 30 Hz aligned timeline")
        target = np.broadcast_to(initial, (len(rows), len(names))).astype(np.float32, copy=True)
        if source != "state":
            action = data["action"][rows]
            if action.shape != (len(rows), 27):
                raise ValueError("Expected 27 action columns")
            target[:, [names.index(n) for n in commands]] = action
        if source != "action":  # Only the optional comparison runs need recorded feedback.
            states = [usd_name(n) for n in meta["state_joint_names"]]
            if len(states) != 54 or set(states) != set(names):
                raise ValueError("Invalid state joint layout")
            use = [n for n in commands if source == "state" or n.startswith("r_")]
            target[:, [names.index(n) for n in use]] = data["state"][rows][:, [states.index(n) for n in use]]
    if not np.isfinite(target).all():
        raise ValueError("Non-finite target")
    return rows, times, target


def configure_arm(stage, robot, indices, actor):
    # No Action Graph runs in physics-only Kit. Match the selected USD's
    # damping profile, then refresh gravity compensation each physics step.
    node = stage.GetPrimAtPath("/Workspace/Pi05Control/Impedance")

    def vector(name):
        value = np.asarray(node.GetAttribute("inputs:" + name).Get())
        if value.shape != (7,) or not np.isfinite(value).all():
            raise ValueError(f"Invalid arm drive input {name}")
        return value

    damping = robot.get_dof_dampings().copy()
    if node.HasAttribute("inputs:dampingParameters"):
        profile = "tianji_public_pd"
        kd = 1.5 * (1 + vector("dampingParameters")) * vector("torqueMax") / np.deg2rad(vector("velocityMaxDeg"))
        damping[0, indices] = np.tile(kd, 2)
    else:
        profile = "inertia"
        inertia = 1 / np.diag(np.linalg.inv(robot.get_generalized_mass_matrices()[0]))[indices]
        stiffness = robot.get_dof_stiffnesses()[0, indices]
        damping[0, indices] = 2 * np.tile(vector("dampingRatios"), 2) * np.sqrt(stiffness * inertia)
    robot.set_dof_dampings(damping, actor)
    return profile


def compact_buffers(api):
    # Scratch allocation only. Check PhysX logs for overflow before using results.
    capacities = dict(HeapCapacity=16777216, TempBufferCapacity=4194304, MaxRigidContactCount=65536,
                      MaxRigidPatchCount=16384, MaxDeformableSurfaceContacts=65536,
                      MaxDeformableVolumeContacts=1024, MaxParticleContacts=1024,
                      FoundLostPairsCapacity=32768, TotalAggregatePairsCapacity=32768,
                      CollisionStackSize=33554432)
    for key, count in capacities.items():
        getattr(api, "CreateGpu" + key + "Attr")(count)


def replay(args):
    import omni.physics.tensors as tensors
    import omni.physx as px
    from pxr import PhysxSchema, Usd, UsdGeom, UsdUtils

    stage = Usd.Stage.Open(str(args.scene.resolve()))
    if stage.GetCompositionErrors():
        raise ValueError(f"Incomplete coffee scene: {stage.GetCompositionErrors()}")
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z or UsdGeom.GetStageMetersPerUnit(stage) != 1:
        raise ValueError("Coffee replay requires a Z-up root layer with metersPerUnit = 1")
    stage.SetEditTarget(stage.GetSessionLayer())
    scene = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/Workspace/PhysicsScene"))
    if args.compact_buffers:
        compact_buffers(scene)
    hz = scene.GetTimeStepsPerSecondAttr().Get()
    if not hz or hz % 30:
        raise ValueError("Scene physics frequency must be a multiple of 30 Hz")
    substeps = hz // 30
    mesh = stage.GetPrimAtPath(PROPS + "PaperTrial")
    soft = bool(mesh and mesh.IsActive())
    if args.paper_substeps and not soft:
        raise ValueError("--paper-substeps requires a flexible paper cup scene")
    if soft:
        paper = UsdGeom.Mesh(mesh)
        triangles = np.asarray(paper.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    cache = UsdUtils.StageCache.Get()
    sid = cache.Insert(stage).ToLongInt()
    physics = px.get_physx_simulation_interface()
    if not physics.attach_stage(sid):
        raise RuntimeError("PhysX could not attach the stage")
    try:
        physics.simulate(1 / hz, 0.0)
        physics.fetch_results()
        sim = tensors.create_simulation_view("numpy", stage_id=sid)
        robot = sim.create_articulation_view(BASE)
        if robot.count != 1 or robot.max_dofs != 54:
            raise ValueError("Expected one 54-DOF robot")
        names = list(robot.shared_metatype.dof_names)
        actor = np.array([0], dtype=np.int32)
        indices = [names.index(n) for n in ARMS]
        profile = configure_arm(stage, robot, indices, actor)
        initial = robot.get_dof_position_targets()[0].copy()
        extra = {}
        if args.rollout:
            pose, hand, hw_rows, stamps, step_targets = read_rollout(args.rollout, names, initial, hz)
            if args.recorded_hand:
                apply_hand_profile(robot, names, actor, hand)
            rows = hw_rows[::substeps]
            times = np.arange(len(rows)) / 30
            target = step_targets[::substeps]
            robot.set_dof_position_targets(pose[None, :], actor)
            robot.set_dof_positions(pose[None, :], actor)
            robot.set_dof_velocities(np.zeros_like(pose[None, :]), actor)
            extra.update(rollout=args.rollout.name, hardware_times=stamps,
                         hand_profile=hand["preset"] if args.recorded_hand else "scene")
        else:
            rows, times, target = read_commands(args.npz, names, initial, args.source)
        count = min(len(rows), args.frames or len(rows))
        if args.rollout:
            step_targets = step_targets[:count * substeps]
            extra.update(hardware_rows=hw_rows[:len(step_targets)], substep_targets_rad=step_targets)
        else:
            step_targets = target[:count].repeat(substeps, axis=0)
        if soft:
            if sim.create_surface_deformable_body_view(PROPS + "PaperTrial").count != 1:
                raise RuntimeError("Missing deformable cup")
        else:
            props = [sim.create_rigid_body_view(PROPS + n) for n in ("Cup", "Lid")]
            if any(p.count != 1 for p in props):
                raise RuntimeError("Missing rigid cup or lid")
        kp = robot.get_dof_stiffnesses()[0].copy()
        kd = robot.get_dof_dampings()[0].copy()
        limits = robot.get_dof_max_forces()[0].copy()
        velocity_ref = robot.get_dof_velocity_targets()[0].copy()
        fingers = [i for i, n in enumerate(names) if n.startswith("r_")]
        if not (np.allclose(velocity_ref[fingers], 0) and np.all(limits[fingers] > 0)):
            raise ValueError("Unexpected Wuji MIT_V2 drive settings")
        if not args.recorded_hand and not (np.allclose(kp[fingers], 1) and np.allclose(kd[fingers], .03)):
            raise ValueError("Unexpected default Wuji gains")
        ff = np.zeros_like(robot.get_gravity_compensation_forces())
        tick = 1

        impedance = None

        def advance(ref=None):
            nonlocal tick
            g = robot.get_gravity_compensation_forces()[0].copy()
            ff[0, indices] = g[indices]
            if impedance is not None:
                # The external torque includes section 03 gravity. Replace, never
                # add to, the right arm's original PhysX gravity compensation.
                ff[0, indices[7:]] = impedance.step(
                    robot.get_dof_positions()[0], robot.get_dof_velocities()[0], ref)
            robot.set_dof_actuation_forces(ff, actor)
            physics.simulate(1 / hz, tick / hz)
            physics.fetch_results()
            tick += 1
            return g

        for _ in range(18 * substeps - 1):
            advance()
        if args.rollout:
            # Both trials start with identical measured angles. No state writes during replay.
            robot.set_dof_positions(pose[None, :], actor)
            robot.set_dof_velocities(np.zeros_like(pose[None, :]), actor)
            extra.update(initial_rad=robot.get_dof_positions()[0].copy())
            print("HAND", extra["hand_profile"], "Kp", kp[names.index(RIGHT_HAND[0])], flush=True)
        if args.tianji_impedance:
            from coffee_joint_impedance import RightImpedance, load_joint_force
            session = json.loads((args.rollout / "session.json").read_text(encoding="utf-8"))
            if session.get("arm_mode") != "joint_impedance":
                raise ValueError("Expected a joint_impedance rollout")
            impedance = RightImpedance(load_joint_force(args.tianji_impedance), indices[7:])
            impedance.install(robot, actor)
            extra["scene_profile"] = profile
            profile = "tianji_joint_impedance"
            kp = robot.get_dof_stiffnesses()[0].copy()
            kd = robot.get_dof_dampings()[0].copy()
            limits = robot.get_dof_max_forces()[0].copy()
            print("ARM", profile, "implicit friction", impedance.implicit, "tool", impedance.tool, flush=True)
        print("REPLAY", args.source, count, hz, profile, "surface" if soft else "rigid", flush=True)
        joints, velocities, projected, gravity, objects = [], [], [], [], []
        # Record in world coordinates after fetch_results, before baking disables physics.
        history = [] if args.paper_substeps else None
        for frame in range(count):
            # PhysX integrates the implicit force drive at each substep.
            # Never overwrite joint positions, or add a second PD torque.
            for step in range(substeps):
                if step == 0 or args.rollout:
                    k = frame * substeps + step
                    robot.set_dof_position_targets(step_targets[k:k + 1], actor)
                g = advance(step_targets[frame * substeps + step] if impedance is not None else None)
                gravity.append(ff[0].copy())
                if impedance is not None:
                    gravity[-1][indices[7:]] = impedance.history["gravity"][-1]
                    extra.setdefault("arm_physx_gravity_nm", []).append(g[indices[7:]])
                joints.append(robot.get_dof_positions()[0].copy())
                velocities.append(robot.get_dof_velocities()[0].copy())
                projected.append(robot.get_dof_projected_joint_forces()[0].copy())
                if soft and (history is not None or step == substeps - 1):
                    px.get_physx_interface().update_transformations(False, True)
                    xf = np.asarray(paper.ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
                    vertices = np.asarray(paper.GetPointsAttr().Get())
                    world = vertices @ xf[:3, :3] + xf[3, :3]
                    if history is not None:
                        history.append(world.astype(np.float32))
                    if step == substeps - 1:
                        objects.append(world)
            if not soft:
                objects.append(np.stack([p.get_transforms()[0].copy() for p in props]))
            if frame % 120 == 0:
                print("FRAME", frame, objects[-1][0, :3], flush=True)
        q, dq, projected = map(np.asarray, (joints, velocities, projected))
        if not all(np.isfinite(a).all() for a in (q, dq, projected, gravity, objects)):
            raise RuntimeError("Non-finite physics result")
        # Diagnostic estimate from the drive law, separate from PhysX's
        # measured projected joint forces. Neither measures cup pressure.
        error = step_targets - q
        drive = np.clip(kp * error + kd * (velocity_ref - dq), -limits, limits)
        if impedance is not None:
            extra.update(impedance.outputs())
            # Estimate of external effort plus any implicit friction. Keep the
            # original algorithm output and projected solver forces separately.
            extra["arm_applied_estimate_nm"] = extra["arm_external_nm"] + drive[:, indices[7:]]
        props_out = dict(paper_xyz=objects, triangles=triangles) if soft else dict(poses=objects)
        if history is not None:
            props_out["paper_substeps"] = np.asarray(history)
            if not np.isfinite(props_out["paper_substeps"]).all():
                raise RuntimeError("Non-finite cup vertex during a physics step")
        # The visual replay starts at the first solved pose. For alignment
        # with the recording keep both command and end-of-step timestamps.
        substep_time = np.arange(1, len(q) + 1) / hz
        with args.output.open("xb") as out:
            np.savez_compressed(out, source=args.source, profile=profile, names=names, rows=rows[:count],
                                time=times[:count], targets_rad=target[:count], q_rad=q[substeps-1::substeps],
                                command_time=times[:count], sample_time=substep_time[substeps-1::substeps],
                                substep_time=substep_time, gravity_nm=gravity,
                                physics_hz=hz, q_substeps=q, dq_substeps=dq, kp=kp, kd=kd,
                                velocity_ref=velocity_ref, torque_limit=limits, pd_estimate_nm=drive,
                                projected_nm=projected, **extra, **props_out)
        print("SAVED", args.output, flush=True)
    finally:
        physics.detach_stage()
        cache.Erase(stage)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ("scene", "output"):
        parser.add_argument("--" + flag, type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--npz", type=Path)
    source.add_argument("--rollout", type=Path, help="Right-hand MIT_V2 session directory")
    parser.add_argument("--recorded-hand", action="store_true",
                        help="Apply right-hand gains and torque limits read back for this rollout")
    parser.add_argument("--tianji-impedance", type=Path, metavar="DIR",
                        help="Use a trusted section 03 JointForce Python directory for the right arm")
    parser.add_argument("--source", choices=("action", "state", "arm-action"), default="action")
    parser.add_argument("--frames", type=int)
    parser.add_argument("--paper-substeps", action="store_true",
                        help="Save deformable cup vertices at each physics step, in world metres")
    parser.add_argument("--compact-buffers", action="store_true")
    args = parser.parse_args()
    if args.recorded_hand and not args.rollout:
        parser.error("--recorded-hand requires --rollout")
    if args.tianji_impedance and not args.rollout:
        parser.error("--tianji-impedance requires --rollout")
    if args.rollout and args.source != "action":
        parser.error("--rollout replays commands only")
    if args.output.exists() or (args.frames is not None and args.frames < 1):
        parser.error("Choose a new output and a positive frame count")
    import isaacsim  # noqa: F401
    from isaacsim.simulation_app import AppFramework

    app = AppFramework(argv=["--no-window", "--ext-folder", os.environ["ISAAC_PATH"] + "/extscache",
                             "--enable", "omni.physx.tensors", "--enable", "omni.physx.gpu",
                             "--/app/settings/persistent=false"])
    try:
        replay(args)
    finally:
        app.close()


if __name__ == "__main__":
    main()
