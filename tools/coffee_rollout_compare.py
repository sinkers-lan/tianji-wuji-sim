"""Compare the same right-hand session replayed with scene and recorded drives.

NumPy only. Compare at SDK receipt times on the host monotonic clock, without
optimizing a lag. This never substitutes real angles into the simulated drive.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from coffee_action_replay import RIGHT_HAND


def measurements(path):
    records = []
    previous = None
    with (path / "hardware.jsonl").open(encoding="utf-8") as stream:
        for index, line in enumerate(stream):
            row = json.loads(line)
            if index == 0:
                origin = row["start"]
            state = row["hand_telemetry"]["right_hand"]["state"]
            if state["sdk_seq"] == previous:
                continue
            previous = state["sdk_seq"]
            records.append((state["received_monotonic_s"] - origin, state["effort_nm"],
                            row["feedback"]["right_hand"]))
    t, effort, q = [np.asarray(x, dtype=float) for x in zip(*records)]
    if (not np.all(np.diff(t) > 0) or not np.isfinite(t).all()
            or not all(a.shape == (len(t), 20) and np.isfinite(a).all() for a in (effort, q))):
        raise ValueError("Missing or inconsistent right-hand feedback")
    return t, effort, q


def read_physics(path):
    # Avoid loading large soft-body vertex histories for joint comparisons.
    keys = ("names", "substep_time", "hardware_rows", "hardware_times", "substep_targets_rad",
            "initial_rad", "projected_nm", "pd_estimate_nm", "q_substeps", "kp", "kd",
            "torque_limit", "profile", "rollout", "hand_profile")
    with np.load(path, allow_pickle=False) as data:
        return {k: data[k] for k in keys}


def check_pair(path, scene, recorded):
    for key in ("names", "profile", "substep_time", "hardware_rows", "hardware_times",
                "substep_targets_rad", "initial_rad", "rollout"):
        if not np.array_equal(scene[key], recorded[key]):
            raise ValueError(f"Runs differ in {key}")
    hand = json.loads((path / "hand_control.json").read_text(encoding="utf-8"))["right"]
    if (recorded["rollout"] != path.name or scene["hand_profile"] != "scene"
            or recorded["hand_profile"] != hand["preset"]):
        raise ValueError("Check rollout ID and drive profiles")
    idx = [list(scene["names"]).index(n) for n in RIGHT_HAND]
    rest = np.setdiff1d(np.arange(len(scene["names"])), idx)
    for field, key in (("kp", "kp"), ("kd", "kd"), ("torque_limit", "effort_limit_nm")):
        np.testing.assert_allclose(recorded[field][idx], hand[key], rtol=1e-5)
        np.testing.assert_allclose(recorded[field][rest], scene[field][rest], rtol=1e-5)
    return idx


def sample(t, physics, idx, key):
    steps = physics["substep_time"]
    if t[0] < steps[0] or t[-1] > steps[-1]:
        raise ValueError("Requested time outside simulation")
    values = physics[key][:, idx]
    return np.column_stack([np.interp(t, steps, col) for col in values.T])


def align(path, scene, recorded):
    idx = check_pair(path, scene, recorded)
    t, effort, q = measurements(path)
    steps = scene["substep_time"]
    mask = (t >= steps[0]) & (t <= steps[-1])
    if not mask.any():
        raise ValueError("No overlapping feedback")
    t = t[mask]
    groups = {"sdk": dict(torque=effort[mask], angle=q[mask])}
    for name, run in (("scene", scene), ("recorded", recorded)):
        groups[name] = dict(torque=sample(t, run, idx, "projected_nm"),
                            angle=sample(t, run, idx, "q_substeps"),
                            drive=sample(t, run, idx, "pd_estimate_nm"))
    return t, groups


def stats(t, groups, start, end):
    mask = (t >= start) & (t < end)
    if not mask.any():
        raise ValueError("No samples for requested interval")
    for joint, j in [("all", slice(None)), *[(n, i) for i, n in enumerate(RIGHT_HAND)]]:
        real = groups["sdk"]["torque"][mask, j]
        result = dict(start_s=start, end_s=end, samples=int(mask.sum()), joint=joint,
                      sdk_mean_abs_nm=np.mean(abs(real)))
        for name in ("scene", "recorded"):
            torque = groups[name]["torque"][mask, j]
            diff = torque - real
            angle = groups[name]["angle"][mask, j] - groups["sdk"]["angle"][mask, j]
            drive = groups[name]["drive"][mask, j] - real
            result.update({name + "_mean_abs_nm": np.mean(abs(torque)),
                           name + "_rmse_nm": np.sqrt(np.mean(diff**2)),
                           name + "_mae_nm": np.mean(abs(diff)),
                           name + "_angle_rmse_deg": np.rad2deg(np.sqrt(np.mean(angle**2))),
                           name + "_drive_estimate_rmse_nm": np.sqrt(np.mean(drive**2))})
        yield result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for k in ("rollout", "baseline", "recorded", "output"):
        parser.add_argument("--" + k, type=Path, required=True)
    parser.add_argument("--window", nargs=2, type=float, action="append", metavar=("START", "END"))
    args = parser.parse_args()
    t, groups = align(args.rollout, read_physics(args.baseline), read_physics(args.recorded))
    intervals = [(0, float(np.nextafter(t[-1], np.inf))), *(args.window or [])]
    rows = [row for a, b in intervals for row in stats(t, groups, a, b)]
    with args.output.open("x", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for row in rows[::21]:
        print(f"{row['start_s']:.2f} to {row['end_s']:.2f} s: "
              f"{row['scene_rmse_nm']:.5f} -> {row['recorded_rmse_nm']:.5f} N m RMSE")


if __name__ == "__main__":
    main()
