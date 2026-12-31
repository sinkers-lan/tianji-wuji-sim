"""Compare two Isaac coffee replays to right-arm encoder FK, with no fitted time shift.

Use --scene for a composed USD stage, or --model for an exported [base, parts]
JSON file. Each part starts with parent, joint, axis, frame 0 and inverse frame 1.
Times are seconds after the first hardware command. RMS is over 3D distances.
"""
import argparse
import json
from pathlib import Path

import numpy as np


RIGHT_ARM = [f"Joint{i}_R" for i in range(1, 8)]
HZ = 120
SECONDS = 15


def scene_model(path):
    """Read only right-arm kinematics. The JSON input path works without OpenUSD."""
    from pxr import Usd, UsdGeom, UsdPhysics
    from coffee_trajectory import BASE, joint_frame

    stage = Usd.Stage.Open(str(path.resolve()))
    if stage.GetCompositionErrors():
        raise ValueError(f"Incomplete coffee scene: {stage.GetCompositionErrors()}")
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z or UsdGeom.GetStageMetersPerUnit(stage) != 1:
        raise ValueError("Expected a Z-up coffee scene in metres")
    base = stage.GetPrimAtPath(BASE)
    if not base:
        raise ValueError(f"Missing robot base {BASE}")
    world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(base)
    parent, root = BASE, BASE.GetParentPath()
    parts = {}
    for i, name in enumerate(RIGHT_ARM, 1):
        child = root.AppendChild(f"Link{i}_R")
        joint = UsdPhysics.RevoluteJoint.Get(stage, root.AppendChild(name))
        if (not joint or joint.GetBody0Rel().GetTargets() != [parent]
                or joint.GetBody1Rel().GetTargets() != [child] or not stage.GetPrimAtPath(child)):
            raise ValueError(f"Expected {name} to connect {parent} to {child}")
        prim = joint.GetPrim()
        parts[child.name] = [parent.name, name, joint.GetAxisAttr().Get(),
                             joint_frame(prim, 0), np.linalg.inv(joint_frame(prim, 1))]
        parent = child
    return np.array(world), parts


def flange(model, q):
    """Return world position in mm and orientation for each row of seven radians."""
    base, parts = model
    world = np.asarray(base, dtype=float)
    parent = "Base"
    for i, joint in enumerate(RIGHT_ARM):
        link = f"Link{i + 1}_R"
        body0, name, axis, frame0, inv1 = parts[link][:5]
        if body0 != parent or name != joint or axis not in ("X", "Y", "Z"):
            raise ValueError(f"Unexpected model joint at {link}")
        # USD uses row vectors. Positive rotation around Z maps X to Y.
        a = "XYZ".index(axis)
        b, c = (a + 1) % 3, (a + 2) % 3
        rot = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
        rot[:, b, b] = rot[:, c, c] = np.cos(q[:, i])
        rot[:, b, c] = np.sin(q[:, i])
        rot[:, c, b] = -rot[:, b, c]
        world = np.asarray(inv1) @ rot @ np.asarray(frame0) @ world
        parent = link
    r = world[:, :3, :3]
    # A fixed local rotation of the flange cancels in relative orientation.
    return 1000 * world[:, 3, :3] - 95 * r[:, 1, :], r


def feedback(rollout, t):
    stamps, angles = [], []
    with (rollout / "hardware.jsonl").open(encoding="utf-8") as src:
        for i, line in enumerate(src):
            row = json.loads(line)
            if i == 0:
                origin = row["start"]
            stamps.append(row["feedback_time"] - origin)
            angles.append(row["feedback"]["right_arm"])
            if stamps[-1] >= t[-1]:
                break
    if (not stamps or stamps[0] > t[0] or stamps[-1] < t[-1]
            or not np.isfinite(stamps).all() or np.any(np.diff(stamps) <= 0)
            or np.shape(angles) != (len(stamps), 7) or not np.isfinite(angles).all()):
        raise ValueError("Invalid or incomplete timestamped arm feedback")
    return np.column_stack([np.interp(t, stamps, col) for col in np.deg2rad(angles).T])


def read_run(path, rollout, t):
    with np.load(path, allow_pickle=False) as z:
        if (int(z["physics_hz"]) != HZ or str(z["rollout"]) != rollout.name
                or str(z["source"]) != "action"):
            raise ValueError(f"{path} must replay {rollout.name} actions at {HZ} Hz")
        n = len(t)
        np.testing.assert_allclose(z["substep_time"][:n], t, atol=1e-9, rtol=0)
        names = z["names"].tolist()
        arm = [names.index(name) for name in RIGHT_ARM]
        hand = [j for j, name in enumerate(names) if name.startswith("r_")]
        if len(set(names)) != 54 or len(hand) != 20:
            raise ValueError(f"Unexpected joint layout in {path}")
        fixed = {k: z[k][hand] for k in ("kp", "kd", "torque_limit")}
        fixed.update(initial_rad=z["initial_rad"], targets=z["substep_targets_rad"][:n],
                     hardware_rows=z["hardware_rows"][:n])
        q = z["q_substeps"][:n, arm].astype(float)
        if (q.shape != (n, 7) or fixed["targets"].shape != (n, 54)
                or fixed["initial_rad"].shape != (54,) or fixed["hardware_rows"].shape != (n,)
                or not all(np.isfinite(x).all() for x in [q, *fixed.values()])):
            raise ValueError(f"Invalid or incomplete physics arrays in {path}")
        return names, fixed, q


def metrics(t, ref, sim):
    delta = sim[0] - ref[0]
    distance = np.linalg.norm(delta, axis=1)
    trace = np.einsum("ijk,ijk->i", sim[1], ref[1])
    deg = np.rad2deg(np.arccos(np.clip((trace - 1) / 2, -1, 1)))
    out = {}
    for lo, hi in ((0, 3), (5, 8), (5, 10), (8, 10), (0, 12), (0, 15)):
        if hi > t[-1]:
            continue
        mask = (t >= lo) & (t <= hi)
        out[f"{lo}-{hi}s"] = {
            "n": int(mask.sum()),
            "rms_mm": float(np.sqrt(np.mean(distance[mask] ** 2))),
            "rms_deg": float(np.sqrt(np.mean(deg[mask] ** 2))),
        }
    i = np.searchsorted(t, 6)
    out["6s"] = {"mm": float(distance[i]), "deg": float(deg[i]),
                 "sim_minus_encoder_xyz_mm": delta[i].tolist()}
    return out


def compare(rollout, model, baseline, candidate, seconds=SECONDS):
    t = np.arange(1, HZ * seconds + 1) / HZ
    names, settings, q0 = read_run(baseline, rollout, t)
    other, test, q1 = read_run(candidate, rollout, t)
    if names != other:
        raise ValueError("Joint order changed between runs")
    for name, value in settings.items():
        np.testing.assert_array_equal(test[name], value, err_msg=f"Changed {name}")
    ref = flange(model, feedback(rollout, t))
    return {"rollout": rollout.name, "physics_hz": HZ,
            "baseline": metrics(t, ref, flange(model, q0)),
            "candidate": metrics(t, ref, flange(model, q1))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("rollout", "baseline", "candidate"):
        parser.add_argument("--" + name, type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--scene", type=Path, help="USD scene used in both replays (requires OpenUSD)")
    source.add_argument("--model", type=Path, help="Pre-exported kinematic model JSON")
    parser.add_argument("--seconds", type=int, choices=(12, 15), default=SECONDS)
    args = parser.parse_args()
    model = scene_model(args.scene) if args.scene else json.loads(args.model.read_text(encoding="utf-8"))
    result = compare(args.rollout, model, args.baseline, args.candidate, args.seconds)
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
