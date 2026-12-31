"""Inspect composed arm drives and the embedded controller without starting Kit."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# Linked worktrees can share the OpenUSD wheel next to the main checkout.
locations = [ROOT.parent]
gitfile = ROOT / ".git"
if gitfile.is_file():
    gitdir = gitfile.read_text(encoding="utf-8").strip().removeprefix("gitdir: ")
    common = next((p for p in (ROOT / gitdir).resolve().parents if p.name == ".git"), None)
    if common:
        locations.append(common.parent.parent)
for location in locations:
    for folder in (".usd-tools", ".cad-compare-deps"):
        if (location / folder).is_dir():
            sys.path.append(str(location / folder))

try:
    from pxr import Sdf, Usd, UsdPhysics
except ImportError:
    Usd = None


@unittest.skipIf(Usd is None, "OpenUSD unavailable")
class UsdImpedanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stages = {
            name: Usd.Stage.Open(str(ROOT / f"workspace_{name}.usda"))
            for name in ("pi05", "pi05_cameras", "pi05_pick_place", "coffee", "coffee_paper_contact")
        }

    def test_default_controller(self):
        from build_pi05_scene import PAYLOADS

        for name, stage in self.stages.items():
            with self.subTest(scene=name):
                self.assertFalse(stage.GetCompositionErrors())
                scene = stage.GetPrimAtPath("/Workspace/PhysicsScene")
                self.assertEqual(scene.GetAttribute("physxScene:timeStepsPerSecond").Get(), 120)
                control = stage.GetPrimAtPath("/Workspace/Pi05Control/Impedance")
                self.assertTrue(control.IsActive())
                self.assertEqual(control.GetAttribute("node:type").Get(), "omni.graph.scriptnode.ScriptNode")
                mode = control.GetAttribute("inputs:jointImpedance")
                self.assertEqual(mode.GetTypeName(), Sdf.ValueTypeNames.Bool)
                self.assertIs(mode.Get(), True)
                for side, key in (("L", "leftPayload"), ("R", "rightPayload")):
                    mass, com = PAYLOADS[side]
                    actual = control.GetAttribute("inputs:" + key).Get()
                    self.assertEqual(len(actual), 4)
                    for value, expected in zip(actual, (mass, *com)):
                        self.assertAlmostEqual(value, expected, places=5)

    def test_embedded_script_is_current(self):
        for name, stage in self.stages.items():
            node = stage.GetPrimAtPath("/Workspace/Pi05Control/Impedance")
            script = node.GetAttribute("inputs:script").Get()
            with self.subTest(scene=name):
                compile(script, name, "exec")
            for path in ("pi05_graph_controller.py", "tools/coffee_joint_impedance.py"):
                with self.subTest(scene=name, source=path):
                    source = (ROOT / path).read_text(encoding="utf-8").strip()
                    self.assertTrue(source in script, f"Missing or outdated embedded {path}")

    def test_both_arms_start_at_their_drive_targets(self):
        for name, stage in self.stages.items():
            for side in "LR":
                for i in range(1, 8):
                    with self.subTest(scene=name, side=side, joint=i):
                        joint = stage.GetPrimAtPath(f"/Workspace/Robot/Joint{i}_{side}")
                        drive = UsdPhysics.DriveAPI.Get(joint, "angular")
                        self.assertTrue(drive)
                        q = joint.GetAttribute("state:angular:physics:position").Get()
                        self.assertIsNotNone(q)
                        self.assertAlmostEqual(q, drive.GetTargetPositionAttr().Get(), places=6)
                        self.assertEqual(drive.GetStiffnessAttr().Get(), 0.)
                        self.assertAlmostEqual(drive.GetDampingAttr().Get(), .1)
                        self.assertAlmostEqual(drive.GetMaxForceAttr().Get(), 1.)
                        self.assertEqual(drive.GetTargetVelocityAttr().Get(), 0.)
                        self.assertEqual(drive.GetTypeAttr().Get(), "force")


if __name__ == "__main__":
    unittest.main()
