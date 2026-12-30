"""Import an owned ECAM23.420.SB visual into a private layer. No hardware I/O."""
import argparse
import asyncio
import math
import tempfile
from pathlib import Path

from pxr import Gf, Usd, UsdGeom as G, UsdPhysics as P
import asset_converter_native_bindings as ac

ROOT = Path(__file__).resolve().parent
MACHINE = "/Workspace/CoffeeStation/Machine"
TIME = Usd.TimeCode.Default()


async def convert(src, dest):
    async with ac.OmniAssetConverter(
        str(src), str(dest), ignore_animation=True, ignore_cameras=True,
        ignore_lights=True, preview_surface=True, use_meter_as_world_unit=True,
        disable_instancing=True,
    ) as job:
        if job.get_status() != ac.OmniConverterStatus.OK:
            raise RuntimeError(job.get_detailed_error() or str(job.get_status()))


def bounds(prim):
    cache = G.BBoxCache(TIME, ["default", G.Tokens.render])
    box = cache.ComputeLocalBound(prim).ComputeAlignedBox()
    if box.IsEmpty() or not all(math.isfinite(n) and n > 0 for n in box.GetSize()):
        raise ValueError("Empty or invalid geometry")
    return box


def collision_state(stage):
    machine = stage.GetPrimAtPath(MACHINE)
    return {p.GetPath(): G.Xformable(p).ComputeLocalToWorldTransform(TIME)
            for p in Usd.PrimRange(machine) if p.HasAPI(P.CollisionAPI)}


def install(source, directory, up, yaw, pitch):
    asset = directory / "visual.usdc"
    asyncio.run(convert(source, asset))
    model = Usd.Stage.Open(str(asset))
    if not model.GetDefaultPrim():
        raise ValueError("Converted model lacks a default prim")
    up = up or G.GetStageUpAxis(model)
    entry = "workspace_coffee_pitch.usda" if pitch else "workspace_coffee.usda"
    output = directory / "workspace_coffee_ecam.usda"
    stage = Usd.Stage.CreateNew(str(output))
    G.SetStageUpAxis(stage, G.Tokens.z)
    G.SetStageMetersPerUnit(stage, 1)
    stage.GetRootLayer().subLayerPaths = ["../../" + entry]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/Workspace"))
    before = collision_state(stage)
    if not before:
        raise ValueError("Missing original coffee-machine collisions")
    # The reconstructed tray projects beyond the original station datum.
    machine = stage.GetPrimAtPath(MACHINE)
    front_y = G.BBoxCache(TIME, ["default", G.Tokens.render]).ComputeUntransformedBound(
        machine).ComputeAlignedBox().GetMin()[1]
    for child in stage.GetPrimAtPath(MACHINE).GetChildren():
        if child.IsA(G.Xform):
            G.Imageable(child).CreateVisibilityAttr(G.Tokens.invisible)

    visual = G.Xform.Define(stage, MACHINE + "/ECAMVisual")
    mount = G.Xform.Define(stage, visual.GetPath().AppendChild("Mount"))
    part = G.Xform.Define(stage, mount.GetPath().AppendChild("Orientation"))
    part.AddRotateZOp().Set(yaw)
    if up == "Y":
        part.AddRotateXOp().Set(90)
    ref = stage.OverridePrim(part.GetPath().AppendChild("Model"))
    ref.GetReferences().AddReference("./visual.usdc")
    box = bounds(visual.GetPrim())
    size = box.GetSize()
    scale = 0.238 / size[0]
    print("Visual W/D/H after uniform scaling (mm):",
          [round(v * scale * 1000, 2) for v in size])
    if abs(size[1]*scale - .430) > .025 or abs(size[2]*scale - .350) > .035:
        raise ValueError("Check upright axis, yaw and extra objects before using this model")
    anchor = Gf.Vec3d(box.GetMidpoint()[0], box.GetMin()[1], box.GetMin()[2])
    mount.AddTranslateOp(precision=G.XformOp.PrecisionDouble).Set(Gf.Vec3d(0, front_y, 0) - scale * anchor)
    mount.AddScaleOp(precision=G.XformOp.PrecisionDouble).Set(Gf.Vec3d(scale))
    stage.GetRootLayer().Save()
    verify = Usd.Stage.Open(str(output))
    if collision_state(verify) != before:
        raise ValueError("Machine collision set or transforms changed")
    visible = [p for p in Usd.PrimRange(verify.GetPrimAtPath(MACHINE))
               if p.IsA(G.Gprim) and G.Imageable(p).ComputeVisibility() != G.Tokens.invisible]
    if not visible or any(not p.GetPath().HasPrefix(visual.GetPath()) for p in visible):
        raise ValueError("Expected only imported geometry to be visible")
    print(f"{len(visible)} visible shapes, {len(before)} original colliders")
    print("Preview only. Inspect tray, spouts, textures and front direction:", output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--up", choices=("Y", "Z"), help="Override converted model up axis")
    parser.add_argument("--yaw", type=int, choices=(0, 90, 180, 270), default=0)
    parser.add_argument("--pitch", action="store_true", help="Use pitch-adjusted head camera")
    args = parser.parse_args()
    src = args.model.resolve(strict=True)
    if not src.is_file() or src.suffix.lower() not in (".obj", ".fbx"):
        parser.error("Select a local OBJ or FBX file")
    private = ROOT / "coffee_private"
    private.mkdir(exist_ok=True)
    install(src, Path(tempfile.mkdtemp(dir=private, prefix="ecam-")), args.up, args.yaw, args.pitch)
