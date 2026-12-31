"""Run an external robot-inference session against the Isaac Sim backend."""

from contextlib import ExitStack
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path
import sys
import traceback

from sim_inference import CAMERAS, IsaacBackend


ROOT = Path(__file__).resolve().parent
SCENES = {
    "apple": ROOT / "workspace_pi05_pick_place.usda",
    "coffee": ROOT / "workspace_coffee_paper_contact.usda",
    "coffee-rigid": ROOT / "workspace_coffee.usda",
    "empty": ROOT / "workspace_pi05_cameras.usda",
}


def prepare(argv):
    """Resolve the single public entry point before starting Kit."""
    root = Path(os.environ.get("ROBOT_INFERENCE_ROOT", "~/robot-inference")).expanduser().resolve()
    path = root / "simulation_entry.py"
    if not path.is_file():
        raise RuntimeError(f"Missing {path}. Set ROBOT_INFERENCE_ROOT to a compatible robot-inference checkout.")
    spec = spec_from_file_location("simulation_entry", path)
    module = module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.prepare(argv)


def selection(session):
    # Only known workspace scenes may run the embedded ScriptNode.
    if session.scene not in SCENES:
        raise ValueError(f"Unknown scene {session.scene!r}. Available scenes: {tuple(SCENES)}")
    keys = tuple(session.cameras)
    if not keys or len(set(keys)) != len(keys) or not set(keys) <= CAMERAS.keys():
        raise ValueError(f"Expected distinct camera keys from {tuple(CAMERAS)}, received {keys}")
    return SCENES[session.scene], keys


def run(app, session):
    scene, keys = selection(session)
    import carb.settings
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from pxr import Sdf, Usd, UsdGeom

    # The repository scene embeds the two-arm joint impedance controller.
    carb.settings.get_settings().set_bool("/app/omni.graph.scriptnode/opt_in", True)
    context = omni.usd.get_context()
    stage = context.get_stage()
    view_path = view_camera = None
    if session.gui:
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf

        viewport = get_active_viewport()
        if viewport is not None and stage is not None and stage.GetRootLayer().realPath == str(scene):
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
    root_layer = Sdf.Layer.Find(str(scene))
    if root_layer is not None:
        root_layer.Reload()
    if not context.open_stage(str(scene)):
        raise RuntimeError(f"Could not open {scene}")
    app.update()
    stage = context.get_stage()
    controller = stage.GetPrimAtPath("/Workspace/Pi05Control/Impedance")
    enabled = controller.GetAttribute("inputs:jointImpedance") if controller else None
    if not enabled or enabled.Get() is not True:
        raise RuntimeError("The scene must enable inputs:jointImpedance on /Workspace/Pi05Control/Impedance")

    with ExitStack() as cameras:
        rgb_cameras = {}
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for key in keys:
                path, (height, width) = CAMERAS[key]
                if not stage.GetPrimAtPath(path).IsA(UsdGeom.Camera):
                    raise RuntimeError(f"Expected an existing RGB camera at {path}")
                product = rep.create.render_product(path, (width, height), force_new=True)
                cameras.callback(product.destroy)
                annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
                annotator.attach([product])
                cameras.callback(annotator.detach)
                rgb_cameras[key] = product, annotator

            if session.gui:
                # Keep a scene camera attached to its original mount. Restore
                # the free camera's world pose and optics in the new session.
                camera = UsdGeom.Camera(stage.GetPrimAtPath(view_path)) if view_path else None
                if not camera or not view_path.HasPrefix("/Workspace"):
                    camera = UsdGeom.Camera.Define(stage, "/SimThirdPerson")
                    if view_camera is not None:
                        camera.SetFromCamera(view_camera, Usd.TimeCode.Default())
                    else:
                        pose = Gf.Matrix4d().SetLookAt(
                            Gf.Vec3d(2.65, -3, 2.3), Gf.Vec3d(0, .55, .8), Gf.Vec3d(0, 0, 1)
                        ).GetInverse()
                        camera.AddTransformOp().Set(pose)
                get_active_viewport().camera_path = camera.GetPath()

        cameras.callback(timeline.pause)
        if session.gui:
            # Let the viewport finish opening before starting the physics timeline.
            for _ in range(20):
                app.update()
        return rollout(app, session, context, stage, timeline, rgb_cameras)


def check_arm_drives(robot, names):
    """Verify the graph installed the two-arm drives after physics started."""
    import numpy as np

    indices = [names.index(f"Joint{i}_{side}") for side in "LR" for i in range(1, 8)]
    for label, getter, expected in (
        ("stiffness", robot.get_dof_stiffnesses, 0.0),
        ("damping", robot.get_dof_dampings, 0.1 * 180 / np.pi),
        ("max force", robot.get_dof_max_forces, 1.0),
        ("target velocity", robot.get_dof_velocity_targets, 0.0),
    ):
        values = getter()[0, indices]
        failures = np.flatnonzero(~np.isclose(values, expected))
        if failures.size:
            i = failures[0]
            raise RuntimeError(
                f"Joint impedance is not ready. {names[indices[i]]} {label} is {values[i]}, expected {expected}"
            )


def rollout(app, session, context, stage, timeline, rgb_cameras):
    import numpy as np
    import omni.physics.tensors as tensors
    import omni.replicator.core as rep

    rep.orchestrator.set_capture_on_play(False)

    def step(dt, *, capture=False):
        if not app.is_running() or not timeline.is_playing() or context.get_stage() != stage:
            raise RuntimeError("The simulation stopped or switched stages")
        if dt > 0:
            # At float32 precision 3 x 1/90 falls just short of 4 x 1/120.
            # Round up one ULP so captures see the last PhysX step of the tick.
            dt = float(np.nextafter(np.float32(dt), np.float32(np.inf)))
        try:
            if capture:
                for product, _ in rgb_cameras.values():
                    product.hydra_texture.set_updates_enabled(True)
            rep.orchestrator.step(delta_time=dt, rt_subframes=1, pause_timeline=False,
                                  wait_for_render=capture)
        finally:
            if capture:
                for product, _ in rgb_cameras.values():
                    product.hydra_texture.set_updates_enabled(False)

    def frames():
        images = {}
        for key, (_, annotator) in rgb_cameras.items():
            _, shape = CAMERAS[key]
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
        step(1 / 30, capture=True)  # Warm the renderer before handing off control.
        images = frames()
        if images is not None and all(np.std(image[::16, ::16]) > 1 for image in images.values()):
            break
    else:
        raise RuntimeError("All requested RGB cameras must produce nonblank images")
    print("SIM_CAMERAS", {key: value.shape for key, value in images.items()}, flush=True)

    sim = tensors.create_simulation_view("numpy", stage_id=context.get_stage_id())
    robot = sim.create_articulation_view("/Workspace/Robot/Base")
    def capture():
        step(0, capture=True)
        result = frames()
        if result is None:
            raise RuntimeError("An RGB camera stopped producing frames")
        return result

    backend = IsaacBackend(robot, capture, step)
    check_arm_drives(robot, list(robot.shared_metatype.dof_names))
    print("SIM_JOINT_IMPEDANCE active=both_arms", flush=True)
    start = timeline.get_current_time()
    stats = session.run(backend)
    elapsed = timeline.get_current_time() - start
    print(f"SIM_DONE ticks={stats.completed} writes={stats.writes} sim_time_s={elapsed:.4f} "
          f"handoffs={stats.plans - 1}", flush=True)
    return stats


def run_viewer(app, session):
    import omni.ui as ui

    pending = True

    def request_run():
        nonlocal pending
        pending = True

    window = ui.Window("Simulation Runner", width=265, height=95, dockPreference=ui.DockPreference.LEFT_BOTTOM)
    with window.frame:
        with ui.VStack(spacing=6):
            status = ui.Label("Ready to run", height=22)
            button = ui.Button("Run again", clicked_fn=request_run, height=30)

    while app.is_running():
        if pending:
            pending = False
            button.enabled = False
            status.text = "Running from the initial scene..."
            app.update()
            try:
                run(app, session)
                status.text = "Finished. Run again to reset."
            except Exception as error:
                traceback.print_exc()
                status.text = "Run stopped. See the terminal log."
                print(f"SIM_RUN_STOPPED {error}", flush=True)
            finally:
                button.enabled = True
        app.update()


def main(argv=None):
    session = prepare(sys.argv[1:] if argv is None else argv)
    selection(session)
    from isaacsim import SimulationApp

    app = None
    exit_code = 0
    try:
        app = SimulationApp({"headless": not session.gui})
        if session.gui:
            run_viewer(app, session)
        else:
            run(app, session)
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
