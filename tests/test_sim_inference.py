"""Exercise the Isaac backend without Kit, a policy server or hardware."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import run_pi05_sim
import run_sim
from sim_inference import CAMERAS, IsaacBackend


def hand_names(side):
    fingers = ("index_finger", "middle_finger", "ring_finger", "pinky")
    joints = ["thumb_cmc_flex", "thumb_cmc_abd", "thumb_mcp", "thumb_ip"]
    joints += [f"{finger}_{joint}" for finger in fingers
               for joint in ("mcp_flex", "mcp_abd", "pip", "dip")]
    return [f"{side}_{name}" for name in joints]


GROUPS = {
    "left_arm": [f"Joint{i}_L" for i in range(1, 8)],
    "left_hand": hand_names("l"),
    "right_arm": [f"Joint{i}_R" for i in range(1, 8)],
    "right_hand": hand_names("r"),
}


class BackendTests(unittest.TestCase):
    def setUp(self):
        # PhysX articulation order can differ from the four command groups.
        names = [name for group in GROUPS.values() for name in group]
        names = names[1::2] + names[::2]
        self.indices = {key: [names.index(n) for n in group] for key, group in GROUPS.items()}
        self.robot = Mock(count=1, max_dofs=54, shared_metatype=SimpleNamespace(dof_names=names))
        self.q = np.linspace(-.25, .28, 54)[None, :]
        self.robot.get_dof_positions.return_value = self.q.copy()
        self.robot.get_dof_position_targets.return_value = self.q + .1
        self.robot.get_dof_limits.return_value = np.stack([self.q - 1, self.q + 1.5], axis=-1)
        self.capture, self.advance = Mock(), Mock()
        self.backend = IsaacBackend(self.robot, self.capture, self.advance)

    def test_feedback_targets_and_limits_use_native_joint_order_and_units(self):
        state = self.backend.current()
        self.assertEqual(set(state), set(GROUPS))
        for key, idx in self.indices.items():
            with self.subTest(group=key):
                scale = 180 / np.pi if key.endswith("_arm") else 1.
                q = self.q[0, idx]
                np.testing.assert_allclose(state[key], q * scale, atol=1e-7)
                np.testing.assert_allclose(self.backend.targets[key], (q + .1) * scale, atol=1e-7)
                np.testing.assert_allclose(self.backend.limits[key],
                                           np.column_stack((q - 1, q + 1.5)) * scale)
        self.robot.get_dof_positions.return_value[:] = 0
        np.testing.assert_array_equal(self.backend.current()["left_arm"], np.zeros(7))

    def test_wrong_joint_layout_fails_before_dispatch(self):
        self.robot.shared_metatype.dof_names[0] = "unknown_joint"
        with self.assertRaises(ValueError):
            IsaacBackend(self.robot, self.capture, self.advance)
        self.robot.set_dof_position_targets.assert_not_called()

    def test_one_dispatch_writes_radians_and_advances_once(self):
        command = {}
        expected = self.q + .15
        for key, idx in self.indices.items():
            q = expected[0, idx]
            command[key] = (np.rad2deg(q) if key.endswith("_arm") else q).tolist()
        self.backend.write(command, 1 / 90)
        self.robot.set_dof_position_targets.assert_called_once()
        values, actors = self.robot.set_dof_position_targets.call_args.args
        np.testing.assert_allclose(values, expected, atol=1e-7)
        np.testing.assert_array_equal(actors, [0])
        self.advance.assert_called_once_with(1 / 90)
        self.capture.assert_not_called()

    def test_invalid_command_never_writes_or_steps(self):
        for bad in (np.zeros(19), np.full(20, np.nan)):
            with self.assertRaises(ValueError):
                self.backend.write({**self.backend.current(), "left_hand": bad}, 1 / 90)
        self.robot.set_dof_position_targets.assert_not_called()
        self.advance.assert_not_called()

    def test_image_capture_does_not_send_targets(self):
        self.capture.return_value = {"cam_left_wrist": np.zeros((2, 2, 3), dtype=np.uint8)}
        self.assertEqual(set(self.backend.images()), {"cam_left_wrist"})
        self.capture.assert_called_once_with()
        self.advance.assert_not_called()
        self.robot.set_dof_position_targets.assert_not_called()


class RunnerTests(unittest.TestCase):
    def test_session_selects_scene_and_cameras(self):
        self.assertEqual(CAMERAS["stereo_right"], ("/Workspace/Environment/HeadRGB", (720, 1280)))
        for side in ("left", "right"):
            path = f"/Workspace/Robot/Link7_{side[0].upper()}/WristRGB"
            self.assertEqual(CAMERAS[f"cam_{side}_wrist"], (path, (480, 640)))
        keys = ("stereo_right", "cam_left_wrist")
        scene, selected = run_sim.selection(SimpleNamespace(scene="coffee", cameras=keys))
        self.assertEqual(scene.name, "workspace_coffee_paper_contact.usda")
        self.assertEqual(selected, keys)
        for name, cameras in (("../other.usda", keys), ("empty", ()), ("empty", keys * 2),
                              ("empty", ("unknown",))):
            with self.assertRaises(ValueError):
                run_sim.selection(SimpleNamespace(scene=name, cameras=cameras))

    def test_legacy_cli_uses_the_same_external_session(self):
        self.assertIs(run_pi05_sim.main, run_sim.main)
        with TemporaryDirectory() as root, patch.dict(os.environ, ROBOT_INFERENCE_ROOT=root), \
                patch.dict(sys.modules):
            with self.assertRaises(RuntimeError):
                run_sim.prepare([])
            # Only the external repository needs to understand these options.
            Path(root, "simulation_entry.py").write_text(
                "def prepare(argv): return tuple(argv)\n", encoding="utf-8")
            self.assertEqual(run_sim.prepare(["--unseen-model-option", "value"]),
                             ("--unseen-model-option", "value"))
