"""Run the single-right PI05 policy with the Isaac Sim workspace."""

import argparse
import traceback
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from pathlib import Path
from time import perf_counter

SCENE = Path(__file__).resolve().with_name("workspace_pi05_pick_place.usda")
PROMPT = "用右手抓起红色苹果并放到绿色盘子上"
CONTROL_HZ = 30
HORIZON = 50
# Right thumb feedback in the first frame of the Gen1 PI05 grasp recording.
THUMB_START_RAD = (0.0607995, -0.1491650, 1.1570033, -0.1623212)
ARM_MODES = ("joint_impedance", "position")
ARM_MODE_LABELS = ("Tianji PD", "Position (same PD drive)")
JOINTS = (
    *(f"Joint{i}_R" for i in range(1, 8)),
    *(f"right_finger{finger}_joint{joint}"
      for finger in range(1, 6) for joint in range(1, 5)),
)
CAMERAS = (
    ("observation/image", "/Workspace/Environment/HeadRGB", (720, 1280)),
    ("observation/right_wrist_image", "/Workspace/Robot/Link7_R/WristRGB", (480, 848)),
)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000, help="Local PI05 WebSocket port")
    parser.add_argument("--steps", type=int, default=0, help="Number of 30 Hz action ticks to apply")
    parser.add_argument("--replan-steps", type=int, default=20, help="RTC observation interval in control ticks")
    parser.add_argument("--arm-mode", choices=ARM_MODES, default=ARM_MODES[0], help="Right-arm drive profile")
    parser.add_argument("--no-rate-limit", action="store_true",
                        help="Send joint targets without the arm or hand command step limits")
    parser.add_argument("--timeout", type=float, default=180, help="Inference timeout in seconds")
    parser.add_argument("--prompt", default=PROMPT)
    parser.add_argument("--gui", action="store_true", help="Watch and rerun the rollout in one Isaac Sim window")
    args = parser.parse_args()
    if args.steps < 0 or not 1 <= args.replan_steps < HORIZON:
        parser.error("--steps must be nonnegative and --replan-steps must be between 1 and 49")
    if not 1 <= args.port <= 65535 or not 0 < args.timeout < float("inf"):
        parser.error("--port and --timeout must specify a valid port and a positive finite timeout")
    return args


def run(app, socket, args):
    import carb.settings
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from pxr import Sdf, Usd, UsdGeom

    # The known repository scene embeds the existing gravity compensation graph.
    carb.settings.get_settings().set_bool("/app/omni.graph.scriptnode/opt_in", True)
    context = omni.usd.get_context()
    stage = context.get_stage()
    view_path = view_camera = None
    if args.gui:
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf

        viewport = get_active_viewport()
        if viewport is not None and stage is not None and stage.GetRootLayer().realPath == str(SCENE):
            current_camera = UsdGeom.Camera(stage.GetPrimAtPath(viewport.camera_path))
            if current_camera:
                view_path = current_camera.GetPath()
                view_camera = current_camera.GetCamera(Usd.TimeCode.Default())

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    if stage is not None:
        if rep.orchestrator.get_status() != rep.orchestrator.Status.STOPPED:
            rep.orchestrator.stop()
            rep.orchestrator.wait_until_complete()
        app.update()
        context.close_stage()
        app.update()
    # Reload while the viewport is detached so its render products stay valid.
    root_layer = Sdf.Layer.Find(str(SCENE))
    if root_layer is not None:
        root_layer.Reload()
    if not context.open_stage(str(SCENE)):
        raise RuntimeError(f"Could not open {SCENE}")
    app.update()
    stage = context.get_stage()

    with ExitStack() as cameras:
        rgb_cameras = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for key, path, (height, width) in CAMERAS:
                if not stage.GetPrimAtPath(path).IsA(UsdGeom.Camera):
                    raise RuntimeError(f"Expected an existing RGB camera at {path}")
                product = rep.create.render_product(path, (width, height), force_new=True)
                cameras.callback(product.destroy)
                annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
                annotator.attach([product])
                cameras.callback(annotator.detach)
                product.hydra_texture.set_updates_enabled(False)
                rgb_cameras[key] = (product, annotator)

            if args.gui:
                # Keep a scene camera attached to its original mount. Restore
                # the free camera's world pose and optics in the new session.
                camera = UsdGeom.Camera(stage.GetPrimAtPath(view_path)) if view_path else None
                if not camera or not view_path.HasPrefix("/Workspace"):
                    camera = UsdGeom.Camera.Define(stage, "/Pi05ThirdPerson")
                    if view_camera is not None:
                        camera.SetFromCamera(view_camera, Usd.TimeCode.Default())
                    else:
                        pose = Gf.Matrix4d().SetLookAt(
                            Gf.Vec3d(2.65, -3, 2.3), Gf.Vec3d(0, .55, .8), Gf.Vec3d(0, 0, 1)
                        ).GetInverse()
                        camera.AddTransformOp().Set(pose)
                get_active_viewport().camera_path = camera.GetPath()

        cameras.callback(timeline.pause)
        if args.gui:
            # Let the viewport finish opening before starting the physics timeline.
            for _ in range(20):
                app.update()
        rollout(app, socket, args, context, stage, timeline, rgb_cameras)


def rollout(app, socket, args, context, stage, timeline, rgb_cameras):
    import numpy as np
    import omni.physics.tensors as tensors
    import omni.replicator.core as rep
    from openpi_client import msgpack_numpy
    from pi05_rtc import command_plan, handoff, rtc_observation

    rep.orchestrator.set_capture_on_play(False)

    def step(*, capture=False):
        if not app.is_running() or not timeline.is_playing() or context.get_stage() != stage:
            raise RuntimeError("The simulation stopped or switched stages")
        try:
            if capture:
                for product, _ in rgb_cameras.values():
                    product.hydra_texture.set_updates_enabled(True)
            rep.orchestrator.step(delta_time=1 / CONTROL_HZ, rt_subframes=1, pause_timeline=False,
                                  wait_for_render=capture)
        finally:
            if capture:
                for product, _ in rgb_cameras.values():
                    product.hydra_texture.set_updates_enabled(False)

    def frames():
        images = {}
        for key, _, shape in CAMERAS:
            _, annotator = rgb_cameras[key]
            data = np.asarray(annotator.get_data())
            if not data.size:
                return None
            if data.shape not in ((*shape, 3), (*shape, 4)) or data.dtype != np.uint8:
                raise RuntimeError(f"{key}: unexpected camera data {data.shape} {data.dtype}")
            images[key] = data[:, :, :3].copy()
        return images

    timeline.play()
    app.update()
    for _ in range(100):
        if not timeline.is_playing() and app.is_running() and context.get_stage() == stage:
            timeline.play()
            app.update()
            continue
        step(capture=True)
        images = frames()
        if images is not None and all(np.std(image[::16, ::16]) > 1 for image in images.values()):
            break
    else:
        raise RuntimeError("Both RGB cameras must produce nonblank images")
    print("PI05_SIM_CAMERAS", {key: value.shape for key, value in images.items()}, flush=True)

    sim = tensors.create_simulation_view("numpy", stage_id=context.get_stage_id())
    robot = sim.create_articulation_view("/Workspace/Robot/Base")
    if robot.count != 1 or robot.max_dofs != 54:
        raise RuntimeError("Expected one 54-DoF Tianji/Wuji articulation")
    names = list(robot.shared_metatype.dof_names)
    controlled = [names.index(name) for name in JOINTS]
    held = [index for index in range(len(names)) if index not in controlled]
    limits = robot.get_dof_limits()[0, controlled]
    lower, upper = limits.T
    targets = robot.get_dof_position_targets()
    actors = np.array([0], dtype=np.int32)
    thumb = slice(7, 11)
    thumb_dofs = controlled[thumb]
    thumb_start = np.clip(THUMB_START_RAD, lower[thumb], upper[thumb])
    start_positions = robot.get_dof_positions()
    start_positions[0, thumb_dofs] = thumb_start
    robot.set_dof_positions(start_positions, actors)
    sim.update_articulations_kinematic()
    targets[0, thumb_dofs] = thumb_start
    robot.set_dof_position_targets(targets, actors)
    step(capture=True)

    applied = targets[0, controlled].copy()
    use_rate_limit = not getattr(args, "no_rate_limit", False)
    initial = robot.get_dof_positions()[0].copy()
    from pi05_pd import TargetVelocityEstimator, clear_arm_velocity_targets

    arm_indices = controlled[:7]
    pd_node = stage.GetPrimAtPath("/Workspace/Pi05Control/Impedance")
    filter_seconds = pd_node.GetAttribute("inputs:targetVelocityFilterSeconds").Get()
    velocity_estimator = TargetVelocityEstimator(targets[0, arm_indices], filter_seconds)
    velocity_targets = robot.get_dof_velocity_targets().copy()
    clear_arm_velocity_targets(robot, actors, arm_indices)
    print(f"PI05_SIM_ARM_MODE {args.arm_mode} controller=tianji_public_pd "
          f"target_velocity_filter_s={filter_seconds} command_rate_limit={use_rate_limit}", flush=True)
    packer = msgpack_numpy.Packer()

    def observation():
        obs = frames()
        if obs is None:
            raise RuntimeError("A policy camera stopped producing frames")
        state = robot.get_dof_positions()[0, controlled].astype(np.float32)
        if not np.isfinite(state).all():
            raise RuntimeError("Nonfinite simulated joint feedback")
        obs.update({"observation/state": state, "prompt": args.prompt})
        return obs

    def infer(obs):
        start = perf_counter()
        socket.send(packer.pack(obs))
        reply = socket.recv(timeout=args.timeout)
        if isinstance(reply, str):
            raise RuntimeError(reply)
        actions = np.asarray(msgpack_numpy.unpackb(reply)["actions"], dtype=np.float32)
        if actions.shape != (HORIZON, len(JOINTS)) or not np.isfinite(actions).all():
            raise RuntimeError(f"Invalid policy action chunk: {actions.shape}")
        print(f"PI05_SIM_INFERENCE actions={actions.shape} rtc={'rtc' in obs} "
              f"latency_s={perf_counter() - start:.3f}", flush=True)
        return actions

    first_obs = observation()
    actions = infer(first_obs)
    plan = command_plan(actions, applied, lower, upper, use_rate_limit)
    delay_ticks = 5
    if args.steps > args.replan_steps:
        # The JAX RTC sampler can take much longer on its first call.
        infer(rtc_observation(first_obs, plan, 0, delay_ticks))

    anchor = 0
    request_tick = None
    next_observation_tick = args.replan_steps
    pending = None
    clipped = 0
    handoffs = 0
    waits = 0
    roll_start = timeline.get_current_time()
    with ThreadPoolExecutor(max_workers=1) as planner:
        try:
            for tick in range(args.steps):
                age = tick - anchor
                if pending is not None and (pending.done() or age == HORIZON):
                    if not pending.done():
                        # With no remaining targets, hold simulation time until
                        # the reply arrives. Never replay stale actions.
                        waits += 1
                    arrival = tick - request_tick
                    actions = handoff(plan, pending.result(), request_tick - anchor, arrival)
                    plan = command_plan(actions, applied, lower, upper, use_rate_limit, start=arrival)
                    anchor = request_tick
                    pending = None
                    age = arrival
                    delay_ticks = max(1, arrival)
                    handoffs += 1
                    print(f"PI05_SIM_RTC_HANDOFF tick={tick} overlap_ticks={arrival}", flush=True)
                if pending is None and tick >= next_observation_tick and args.steps - tick > 1:
                    delay = min(delay_ticks, HORIZON - age - 1)
                    obs = rtc_observation(observation(), plan, age, delay)
                    pending = planner.submit(infer, obs)
                    request_tick = tick
                    next_observation_tick = tick + args.replan_steps

                raw = actions[age]
                bounded = np.clip(raw, lower, upper)
                clipped += int(np.count_nonzero(np.abs(raw - bounded) > 1e-6))
                applied = plan[age]
                targets[0, controlled] = applied
                velocity_targets[0, arm_indices] = velocity_estimator.update(
                    targets[0, arm_indices], 1 / CONTROL_HZ)
                robot.set_dof_position_targets(targets, actors)
                robot.set_dof_velocity_targets(velocity_targets, actors)
                # Finish the next observation on the physics step that reaches its pose.
                capture = next_observation_tick <= tick + 1 < args.steps - 1
                step(capture=capture)
        finally:
            clear_arm_velocity_targets(robot, actors, arm_indices)
            if pending is not None and not pending.done():
                socket.close()

    delta = np.abs(robot.get_dof_positions()[0] - initial)
    elapsed = timeline.get_current_time() - roll_start
    print(f"PI05_SIM_DONE ticks={args.steps} sim_time_s={elapsed:.4f} "
          f"right_arm_delta_deg={np.rad2deg(delta[controlled[:7]].max()):.4f} "
          f"right_hand_delta_deg={np.rad2deg(delta[controlled[7:]].max()):.4f} "
          f"left_delta_deg={np.rad2deg(delta[held].max()):.4f} "
          f"joint_limit_clips={clipped} rtc_handoffs={handoffs} rtc_waits={waits}", flush=True)


def run_policy(app, args):
    import websockets.sync.client
    from openpi_client import msgpack_numpy

    with websockets.sync.client.connect(
        f"ws://127.0.0.1:{args.port}", open_timeout=5, close_timeout=1, compression=None, max_size=None
    ) as socket:
        metadata = msgpack_numpy.unpackb(socket.recv(timeout=5))
        if metadata.get("action_horizon") != HORIZON:
            raise RuntimeError(f"Expected a PI05 server with a {HORIZON}-frame action horizon")
        print(f"PI05_SIM_POLICY {metadata.get('checkpoint', 'unknown checkpoint')}", flush=True)
        run(app, socket, args)


def run_viewer(app, args):
    import omni.ui as ui

    pending = True

    def request_run():
        nonlocal pending
        pending = True

    window = ui.Window("PI05 Runner", width=265, height=157, dockPreference=ui.DockPreference.LEFT_BOTTOM)
    with window.frame:
        with ui.VStack(spacing=6):
            status = ui.Label("Ready to run", height=22)
            mode = ui.ComboBox(ARM_MODES.index(args.arm_mode), *ARM_MODE_LABELS, height=24)
            with ui.HStack(height=22):
                rate_limit = ui.CheckBox(width=22)
                rate_limit.model.set_value(not args.no_rate_limit)
                ui.Label("Limit arm and hand command steps")
            button = ui.Button("Run again", clicked_fn=request_run, height=30)

    while app.is_running():
        if pending:
            pending = False
            button.enabled = False
            mode.enabled = False
            rate_limit.enabled = False
            selected = mode.model.get_item_value_model().as_int
            run_args = argparse.Namespace(**{
                **vars(args), "arm_mode": ARM_MODES[selected],
                "no_rate_limit": not rate_limit.model.as_bool,
            })
            status.text = "Running from the initial scene..."
            app.update()
            try:
                run_policy(app, run_args)
                status.text = "Finished. Run again to reset."
            except Exception as error:
                traceback.print_exc()
                status.text = "Run stopped. See the terminal log."
                print(f"PI05_SIM_RUN_STOPPED {error}", flush=True)
            finally:
                mode.enabled = True
                rate_limit.enabled = True
                button.enabled = True
        app.update()


def main():
    args = parse_args()
    from isaacsim import SimulationApp

    app = None
    exit_code = 0
    try:
        app = SimulationApp({"headless": not args.gui})
        if args.gui:
            run_viewer(app, args)
        else:
            run_policy(app, args)
    except KeyboardInterrupt:
        exit_code = 130
    except Exception:
        traceback.print_exc()
        exit_code = 1
    finally:
        if app is not None:
            app.close(exit_code=exit_code)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
