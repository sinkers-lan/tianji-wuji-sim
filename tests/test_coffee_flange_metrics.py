"""Offline right-arm FK and physical-time window checks."""
from importlib.util import find_spec
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from coffee_flange_metrics import RIGHT_ARM, flange, metrics, scene_model


class CoffeeFlange(unittest.TestCase):
    def test_flange_offset_rotation_and_windows(self):
        parts = {f"Link{i}_R": ["Base" if i == 1 else f"Link{i-1}_R", name,
                               "Z", np.eye(4), np.eye(4)]
                 for i, name in enumerate(RIGHT_ARM, 1)}
        model = np.eye(4), parts
        t = np.arange(1, 1441) / 120
        q = np.zeros((len(t), 7))
        ref = flange(model, q)
        q[(t >= 5) & (t <= 10), 6] = np.pi / 2
        result = metrics(t, ref, flange(model, q))
        np.testing.assert_allclose(result["6s"]["sim_minus_encoder_xyz_mm"], [95, 95, 0])
        self.assertEqual(result["0-3s"], {"n": 360, "rms_mm": 0, "rms_deg": 0})
        self.assertEqual(result["5-10s"]["n"], 601)
        self.assertAlmostEqual(result["5-10s"]["rms_deg"], 90)
        self.assertAlmostEqual(result["0-12s"]["rms_mm"], 95 * np.sqrt(2 * 601 / 1440))

    @unittest.skipUnless(find_spec("pxr"), "requires OpenUSD")
    def test_scene_matches_authored_wrist(self):
        from pxr import Usd, UsdGeom
        path = ROOT / "workspace_coffee_paper_contact.usda"
        stage = Usd.Stage.Open(str(path))
        root = "/Workspace/Robot/"
        angles = [stage.GetPrimAtPath(root + name).GetAttribute("state:angular:physics:position").Get()
                  for name in RIGHT_ARM]
        xyz, rotation = flange(scene_model(path), np.deg2rad([angles]))
        link = stage.GetPrimAtPath(root + "Link7_R")
        world = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(link))
        np.testing.assert_allclose(rotation[0], world[:3, :3], atol=1e-6)
        np.testing.assert_allclose(xyz[0], ([0, -95, 0, 1000] @ world)[:3], atol=.001)


if __name__ == "__main__":
    unittest.main()
