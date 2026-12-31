"""Check the tabletop as composed for each Isaac Sim entry point."""
from pathlib import Path
import unittest

try:
    from pxr import Usd, UsdPhysics
except ImportError:
    Usd = None

ROOT = Path(__file__).resolve().parents[1]
PROPS = "/Workspace/CoffeeStation/Props"


@unittest.skipIf(Usd is None, "OpenUSD unavailable")
class CoffeeStationTests(unittest.TestCase):
    def test_tabletop_variants(self):
        for suffix in ("", "_paper_contact", "_photo", "_photo_open", "_photo_ice",
                       "_photo_flex", "_photo_capped"):
            with self.subTest(scene=suffix):
                stage = Usd.Stage.Open(str(ROOT / f"workspace_coffee{suffix}.usda"))
                self.assertFalse(stage.GetCompositionErrors())
                props = stage.GetPrimAtPath(PROPS)
                names = {child.GetName() for child in props.GetChildren()}
                self.assertEqual("Cup" in names, suffix == "")
                self.assertEqual("PaperTrial" in names, suffix == "_paper_contact")
                self.assertNotIn("CupLid", names)
                self.assertIn("CupRack", names)
                rack = props.GetChild("CupRack")
                self.assertFalse(rack.GetChild("Stock"))
                dispenser = rack.GetChild("Dispenser")
                stack = dispenser.GetChild("Stack")
                self.assertEqual([c.GetName() for c in stack.GetChildren()],
                                 ["Cup01", "Cup02", "Cup03", "Cup04"])
                for index in range(6):
                    spring = UsdPhysics.PrismaticJoint(dispenser.GetChild(f"Spring{index}"))
                    self.assertAlmostEqual(spring.GetUpperLimitAttr().Get(), .0026)
                for prim in Usd.PrimRange(props):
                    for rel in prim.GetAuthoredRelationships():
                        for target in rel.GetTargets():
                            self.assertTrue(stage.GetPrimAtPath(target.GetPrimPath()), str(target))
                self.assertTrue(props.GetChild("Lid").GetChild("Flap"))
                self.assertEqual(sum(p.HasAPI(UsdPhysics.CollisionAPI)
                                     for p in Usd.PrimRange(props.GetChild("Lid"))), 98)
                for part in ("IceScoop", "Lid"):
                    body = props.GetChild(part)
                    self.assertTrue(body.HasAPI(UsdPhysics.RigidBodyAPI))
                    self.assertTrue(any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(body)))

                maker = props.GetChild("IceMaker")
                hinge = UsdPhysics.RevoluteJoint(maker.GetChild("Hinge"))
                self.assertEqual(hinge.GetLowerLimitAttr().Get(), 0)
                self.assertEqual(hinge.GetUpperLimitAttr().Get(), 106)
                self.assertEqual(hinge.GetBody0Rel().GetTargets(), [maker.GetChild("Housing").GetPath()])
                self.assertEqual(hinge.GetBody1Rel().GetTargets(), [maker.GetChild("Lid").GetPath()])
                ice = maker.GetChild("IceDisplay")
                self.assertEqual(bool(ice), suffix == "_photo_ice")
                if ice:
                    self.assertFalse(any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(ice)))

    def test_tray_matches_dispenser(self):
        for soft in (False, True):
            with self.subTest(soft=soft):
                name = "workspace_coffee_paper_contact.usda" if soft else "workspace_coffee.usda"
                stage = Usd.Stage.Open(str(ROOT / name))
                props = stage.GetPrimAtPath(PROPS)
                cup = stage.GetPrimAtPath(PROPS + "/CupRack/Dispenser/Stack/Cup01")
                tray = props if soft else props.GetChild("Cup")
                for part in Usd.PrimRange(cup):
                    if soft and part == cup:
                        continue
                    target = stage.GetPrimAtPath(part.GetPath().ReplacePrefix(cup.GetPath(), tray.GetPath()))
                    self.assertEqual(part.GetAppliedSchemas(), target.GetAppliedSchemas())
                    for attr in part.GetAuthoredAttributes():
                        if attr.GetName() == "xformOp:translate" and (
                                part == cup or (soft and part.GetParent() == cup)):
                            continue
                        self.assertEqual(attr.Get(), target.GetAttribute(attr.GetName()).Get(),
                                         str(attr.GetPath()))
                if soft:
                    wall = props.GetChild("PaperTrial")
                    self.assertEqual(len(wall.GetAttribute("points").Get()), 1009)
                    self.assertEqual(len(wall.GetAttribute("omniphysics:restTriVtxIndices").Get()), 1692)
                    for name in ("FoldedFoot", "RolledLip"):
                        weld = props.GetChild(name + "Weld")
                        self.assertEqual(weld.GetRelationship("omniphysics:src0").GetTargets(),
                                         [wall.GetPath()])
                        self.assertEqual(weld.GetRelationship("omniphysics:src1").GetTargets(),
                                         [props.GetChild(name).GetPath()])
