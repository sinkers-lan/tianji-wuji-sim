"""Bake 54 measured joint angles (degrees) into a visual-only Wuji coffee USD.

Example: python tools/coffee_trajectory.py --scene workspace_coffee.usda \
    --npz joints.npz --output coffee_replay.usdc --fps 30
The NPZ contains time (seconds from zero), q (N,54), and names (54 USD names).
Alternatively pass the 30 Hz coffee export's aligned.npz beside manifest.json.
An offline PhysX result can also be baked from time, names, q_rad, poses
(world XYZ in metres and XYZW for Cup and Lid). Neither input sends commands.
The original timestamps are preserved, including nonuniform sampling.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt


BASE = Sdf.Path("/Workspace/Robot/Base")


def usd_name(name):
    side, channel = name.split("_", 1)
    prefix = {"left": "l", "right": "r"}[side]
    if channel.startswith("joint_"):
        return f"Joint{int(channel[6:])}_{prefix.upper()}"
    return f"{prefix}_{channel}"


def read_samples(path):
    with np.load(path, allow_pickle=False) as data:
        if "state" in data:
            meta = json.loads(path.with_name("manifest.json").read_text(encoding="utf-8"))
            if not meta["joint_units"].lower().startswith("radians"):
                raise ValueError("Expected aligned state in radians")
            names = np.array([usd_name(s) for s in meta["state_joint_names"]])
            valid = np.flatnonzero(data["valid_rows"])
            if not valid.size or np.any(np.diff(valid) != 1):
                raise ValueError("Expected one continuous run of valid samples")
            stamp = data["timestamp_ns"][valid]
            time = (stamp - stamp[0]) / 1e9
            q = np.rad2deg(data["state"][valid].astype(np.float64))
            print(f"Source video frames {valid[0]} through {valid[-1]} (zero based)")
        elif "q_rad" in data:
            time = np.asarray(data["time"], dtype=np.float64)
            q = np.rad2deg(data["q_rad"].astype(np.float64))
            names = data["names"].astype(str)
        else:
            time = np.asarray(data["time"], dtype=np.float64)
            q = np.asarray(data["q"], dtype=np.float64)
            names = data["names"].astype(str)
    if time.ndim != 1 or not time.size or time[0] != 0 or np.any(np.diff(time) <= 0):
        raise ValueError("time must increase strictly from zero")
    if q.shape != (time.size, 54) or names.shape != (54,) or len(set(names)) != 54:
        raise ValueError("Expected q[N,54] and 54 unique USD joint names")
    if not np.isfinite(time).all() or not np.isfinite(q).all():
        raise ValueError("Non-finite time or joint angle")
    return time, dict(zip(names.tolist(), q.T))


def joint_frame(prim, index):
    rot = prim.GetAttribute(f"physics:localRot{index}").Get()
    pos = prim.GetAttribute(f"physics:localPos{index}").Get()
    frame = Gf.Matrix4d(1).SetRotate(Gf.Quatd(rot).GetNormalized())
    return np.array(frame.SetTranslateOnly(Gf.Vec3d(pos)))


def axis_matrices(axis, degrees):
    # USD uses row vectors. A positive rotation about Z maps X to Y.
    i = "XYZ".index(axis)
    j, k = (i + 1) % 3, (i + 2) % 3
    a = np.deg2rad(degrees)
    rot = np.broadcast_to(np.eye(4), (len(a), 4, 4)).copy()
    rot[:, j, j] = rot[:, k, k] = np.cos(a)
    rot[:, j, k] = np.sin(a)
    rot[:, k, j] = -rot[:, j, k]
    return rot


def forward_kinematics(stage, angles):
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    base = stage.GetPrimAtPath(BASE)
    if not base:
        raise ValueError(f"Missing robot base {BASE}")
    world = {BASE: np.array(cache.GetLocalToWorldTransform(base))}
    edges = []
    for prim in Usd.PrimRange(base.GetParent()):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = UsdPhysics.Joint(prim)
        a = joint.GetBody0Rel().GetTargets()
        b = joint.GetBody1Rel().GetTargets()
        if not a and b == [BASE]:  # fixed anchor to world
            continue
        if len(a) != 1 or len(b) != 1:
            raise ValueError(f"Unexpected joint endpoints at {prim.GetPath()}")
        edges.append((prim, a[0], b[0]))
    used = set()
    while edges:
        pending = []
        for joint, a, b in edges:
            if a not in world:
                pending.append((joint, a, b))
                continue
            if b in world:
                raise ValueError(f"Multiple parents for {b}")
            local = np.linalg.inv(joint_frame(joint, 1))
            if joint.IsA(UsdPhysics.RevoluteJoint):
                name = joint.GetName()
                if name not in angles or name in used:
                    raise ValueError(f"Missing or ambiguous joint {name}")
                used.add(name)
                axis = joint.GetAttribute("physics:axis").Get()
                local = local @ axis_matrices(axis, angles[name])
            elif not joint.IsA(UsdPhysics.FixedJoint):
                raise ValueError(f"Unsupported joint at {joint.GetPath()}")
            # Includes both Mount_* fixed joints and the fingers' fixed covers.
            world[b] = local @ joint_frame(joint, 0) @ world[a]
        if len(pending) == len(edges):
            raise ValueError(f"Disconnected joint {pending[0][0].GetPath()}")
        edges = pending
    if used != set(angles):
        raise ValueError(f"Unused joint channels: {sorted(set(angles) - used)}")
    for path, transform in world.items():
        if path == BASE:
            continue
        body = stage.GetPrimAtPath(path)
        if UsdGeom.Xformable(body).GetResetXformStack():
            yield body, transform
            continue
        parent = body.GetParent()
        # Keep the original Wuji_left/right container transforms untouched.
        parent_world = world.get(parent.GetPath())
        if parent_world is None:
            parent_world = np.array(cache.GetLocalToWorldTransform(parent))
        yield body, transform @ np.linalg.inv(parent_world)


def orientations(matrices):
    # Convert row-vector matrices to scalar-first unit quaternions. The four
    # rows below are proportional to q[i] * q. Choose the best-conditioned row.
    r = matrices[:, :3, :3]
    x, y, z = r[:, 0, 0], r[:, 1, 1], r[:, 2, 2]
    wx, wy, wz = r[:, 1, 2]-r[:, 2, 1], r[:, 2, 0]-r[:, 0, 2], r[:, 0, 1]-r[:, 1, 0]
    xy, xz, yz = r[:, 0, 1]+r[:, 1, 0], r[:, 0, 2]+r[:, 2, 0], r[:, 1, 2]+r[:, 2, 1]
    rows = np.array([[1+x+y+z, wx, wy, wz], [wx, 1+x-y-z, xy, xz],
                     [wy, xy, 1-x+y-z, yz], [wz, xz, yz, 1-x-y+z]]).transpose(2, 0, 1)
    q = rows[np.arange(len(r)), np.argmax(np.diagonal(rows, axis1=1, axis2=2), axis=1)]
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    flip = np.sum(q[1:] * q[:-1], axis=1) < 0
    q[1:] *= np.cumprod(np.where(flip, -1, 1))[:, None]
    return q


def animate(layer, body, matrices, codes):
    xf = UsdGeom.Xformable(body)
    reset = xf.GetResetXformStack()
    translate = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "coffeePlayback")
    orient = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, "coffeePlayback")
    xf.SetXformOpOrder([translate, orient], reset)
    pos = np.broadcast_to(matrices, (len(codes), 4, 4))
    xyz = pos[:, 3, :3].tolist()
    quats = orientations(pos).tolist()
    translate.Set(Gf.Vec3d(*xyz[0]))
    orient.Set(Gf.Quatd(*quats[0]))
    tpath, rpath = translate.GetAttr().GetPath(), orient.GetAttr().GetPath()
    with Sdf.ChangeBlock():
        for time, p, q in zip(codes, xyz, quats):
            layer.SetTimeSample(tpath, time, Gf.Vec3d(*p))
            layer.SetTimeSample(rpath, time, Gf.Quatd(*q))


def simulated_props(stage, path, frames):
    with np.load(path, allow_pickle=False) as data:
        if "q_rad" not in data or "paper_xyz" in data:
            return []
        poses = np.asarray(data["poses"], dtype=np.float64)
    if poses.shape != (frames, 2, 7) or not np.isfinite(poses).all():
        raise ValueError("Expected poses[N,2,7] with finite cup and lid poses")
    result = []
    for name, samples in zip(("Cup", "Lid"), poses.transpose(1, 0, 2)):
        obj = stage.GetPrimAtPath(f"/Workspace/CoffeeStation/Props/{name}")
        parent = UsdGeom.Xformable(obj.GetParent()).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()
        )
        transforms = []
        for x, y, z, a, b, c, d in samples:
            rotation = Gf.Quatd(d, a, b, c)
            if abs(rotation.GetLength() - 1) > 1e-3:
                raise ValueError(f"Invalid orientation for {name}")
            xf = Gf.Matrix4d(1).SetRotate(rotation.GetNormalized())
            transforms.append(np.array(xf.SetTranslateOnly(Gf.Vec3d(x, y, z))))
        result.append((obj, np.array(transforms) @ np.linalg.inv(np.array(parent))))
    return result


def animate_paper(stage, path, codes):
    """Use solved world-space vertices, without a second deformable solve."""
    with np.load(path, allow_pickle=False) as data:
        if "paper_xyz" not in data:
            return False
        points = np.asarray(data["paper_xyz"], dtype=np.float32)
        faces = data["triangles"]
    if (points.ndim != 3 or points.shape[0] != len(codes) or points.shape[-1] != 3
            or not np.isfinite(points).all() or faces.ndim != 2 or faces.shape[-1] != 3
            or not np.issubdtype(faces.dtype, np.integer) or not faces.size
            or faces.min() < 0 or faces.max() >= points.shape[1]):
        raise ValueError("Invalid simulated paper mesh")
    props = "/Workspace/CoffeeStation/Props/"
    reinforcements = [f"LipArc{i:02d}{suffix}" for i in range(6) for suffix in ("Weld", "")]
    for name in ("Cup", "PaperTrial", "RolledLipWeld", "FoldedFootWeld", "RolledLip", "FoldedFoot",
                 *reinforcements):
        prim = stage.GetPrimAtPath(props + name)
        if prim and prim.IsActive():
            prim.SetActive(False)
    mesh = UsdGeom.Mesh.Define(stage, props + "PaperPlayback")
    mesh.SetResetXformStack(True)
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr(faces.ravel().tolist())
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([(0.56, 0.28, 0.062)])
    attr = mesh.CreatePointsAttr()
    attr.Set(Vt.Vec3fArray.FromNumpy(points[0]))
    for code, xyz in zip(codes, points):
        attr.Set(Vt.Vec3fArray.FromNumpy(xyz), code)
    return True


def disable_simulation(stage):
    deactivate = []
    for prim in stage.Traverse():
        if prim.GetTypeName() == "OmniGraph" or prim.IsA(UsdPhysics.Scene):
            deactivate.append(prim)
        elif prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
        else:
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    for prim in deactivate:
        prim.SetActive(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--npz", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fps", type=float, default=30)
    args = parser.parse_args()
    scene = args.scene.resolve(strict=True)
    output = args.output.resolve()
    if output.parent not in (scene.parent, scene.parent/"coffee_private") or output.suffix not in (".usda", ".usdc", ".usd"):
        parser.error("Write the USD beside the scene or in its coffee_private directory")
    if output.exists():
        parser.error("Choose a new output file")
    if not np.isfinite(args.fps) or args.fps <= 0:
        parser.error("fps must be positive")
    time, angles = read_samples(args.npz)
    codes = (time * args.fps).tolist()
    source = Usd.Stage.Open(str(scene))
    if source.GetCompositionErrors():
        raise ValueError(f"Cannot compose {scene}: {source.GetCompositionErrors()}")
    poses = list(forward_kinematics(source, angles))
    props = simulated_props(source, args.npz, len(codes))
    output.parent.mkdir(exist_ok=True)
    stage = Usd.Stage.CreateNew(str(output))
    layer = stage.GetRootLayer()
    layer.subLayerPaths = [("./" if output.parent == scene.parent else "../") + scene.name]
    layer.documentation = ("Visual playback of simulated joints and simulated cup and lid."
                           if props else "Recorded Wuji coffee joints. Props remain static.")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/Workspace"))
    stage.SetTimeCodesPerSecond(args.fps)
    stage.SetFramesPerSecond(args.fps)
    stage.SetStartTimeCode(codes[0])
    stage.SetEndTimeCode(codes[-1])
    UsdGeom.SetStageMetersPerUnit(stage, UsdGeom.GetStageMetersPerUnit(source))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(source))
    disable_simulation(stage)
    if animate_paper(stage, args.npz, codes):
        layer.documentation = "Simulated joints and deformable cup. Lid remains static."
    for body, matrices in poses + props:
        animate(layer, stage.GetPrimAtPath(body.GetPath()), matrices, codes)
    if not layer.Save():
        raise IOError(f"Cannot save {output}")
    print(f"{output}: {len(codes)} samples, {time[-1]:.3f} s, {len(poses)} bodies")


if __name__ == "__main__":
    main()
