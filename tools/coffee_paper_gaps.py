"""Check a solved split-case coffee replay. Distances are geometry checks, not forces."""
import argparse
import csv
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics


def collider(stage, path):
    prim = stage.GetPrimAtPath("/Workspace/CoffeeStation/Machine/" + path)
    if not (prim and prim.IsActive() and prim.HasAPI(UsdPhysics.CollisionAPI)
            and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
            and UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() == "convexHull"):
        raise ValueError(f"Missing active convex collider {path}")
    mesh = UsdGeom.Mesh(prim)
    xf = np.asarray(mesh.ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    xyz = np.asarray(mesh.GetPointsAttr().Get()) @ xf[:3, :3] + xf[3, :3]
    return xyz * 1000, mesh


def front_planes(stage):
    points, mesh = collider(stage, "Case/PanelFront")
    if not np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3):
        raise ValueError("Expected triangulated centre panel")
    faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    a, b, c = points[faces].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    normals[np.sum(normals * (a - points.mean(0)), axis=1) < 0] *= -1
    offsets = (normals * a).sum(1)
    if not np.isfinite(normals).all() or (points @ normals.T - offsets).max() > .001:
        raise ValueError("Inconsistent convex panel faces")
    return normals, offsets


def nozzle_bound(cup, tip):
    # A separating direction gives a lower bound even for a non-convex cup.
    # Zero means inconclusive. Refine only when their boxes are close.
    delta = np.maximum(tip.min(0) - cup.max(0), cup.min(0) - tip.max(0))
    bound = np.linalg.norm(np.maximum(delta, 0))
    if bound < 10:
        d = tip.mean(0) - cup.mean(0)
        for _ in range(100):
            if np.linalg.norm(d) <= bound + 1e-5:
                break
            u = d / np.linalg.norm(d)
            p = tip[np.argmin(tip @ u)] - cup[np.argmax(cup @ u)]
            bound = max(bound, p @ u)
            step = d - p
            d -= np.clip((step @ d) / (step @ step + 1e-20), 0, 1) * step
    return bound


def measure(scene, source, output):
    stage = Usd.Stage.Open(str(scene.resolve()))
    if stage.GetCompositionErrors() or UsdGeom.GetStageMetersPerUnit(stage) != 1:
        raise ValueError("Expected complete metre-scale coffee scene")
    normals, offsets = front_planes(stage)
    tray = collider(stage, "DripTray/Support")[0][:, 2].max()
    tips = [collider(stage, f"Dispenser/{side}_Convex")[0] for side in ("L", "R")]
    with np.load(source, allow_pickle=False) as data:
        vertices = data["paper_substeps"]
        times = data["substep_time"]
        hz = int(data["physics_hz"])
    if (hz < 30 or hz % 30 or not len(times) or vertices.ndim != 3
            or vertices.shape[0] != len(times) or vertices.shape[1] not in (865, 1009)
            or vertices.shape[2] != 3
            or not np.isfinite(vertices).all()):
        raise ValueError("Expected full physics-step vertex history for the 36-column cup")
    rest = float(vertices[0, :, 2].min()) * 1000
    with output.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "action_index", "bottom_minus_tray_height_mm", "bottom_lift_mm",
                         "foot_x_mm", "foot_y_mm", "foot_z_mm", "rim_short_mm", "rim_long_mm",
                         "front_gap_proxy_mm", "nozzles_separation_lower_bound_mm"])
        for i, sample in enumerate(vertices):
            xyz = sample.astype(float) * 1000
            bottom = xyz[:, 2].min()
            # The nested cup appends four seam rings. Its inner floor (vertex 0)
            # sits 7.86 mm above the support edge, so measure the foot at ring 4.
            rings = xyz[1:865].reshape(24, 36, 3)
            foot = rings[4].mean(axis=0) if len(xyz) == 1009 else xyz[0]
            ring = rings[21]
            diameters = np.linalg.norm(ring[:18] - ring[18:], axis=1)
            # Negative inside the panel. Outside, this is a face-plane
            # clearance estimate and can underestimate edge distances.
            front = (xyz @ normals.T - offsets).max(axis=1).min()
            nozzle = min(nozzle_bound(xyz, tip) for tip in tips)
            writer.writerow([times[i], i // (hz // 30), bottom - tray, bottom - rest,
                             *foot, diameters.min(), diameters.max(), front, nozzle])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=Path("workspace_coffee_paper_contact.usda"))
    parser.add_argument("--npz", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    measure(args.scene, args.npz, args.output)
