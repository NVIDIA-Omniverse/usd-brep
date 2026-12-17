# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import math
import os
import tempfile
import threading
import unittest
from pathlib import Path

if os.name == "nt":
    dll_directories = [
        os.add_dll_directory(os.path.abspath(p)) for p in os.environ["PATH"].split(os.pathsep) if os.path.isdir(p)
    ]

import _omni_solid as sm
from pxr import Gf, Plug, Sdf, Usd, UsdGeom

# Two unit balls 1.5 apart overlap in a lens of volume pi (4 r + d) (2 r - d)^2 / 12.
LENS_VOLUME = math.pi * (4 + 1.5) * 0.5**2 / 12

# Name: (part, translate, scale). A/B interpenetrate, C/D touch, F is inside E, scaled G/H cross, and balls S1/S2
# overlap in a lens no sample point reaches, so the sampled test reads it as touching.
PLACEMENTS = {
    "A": ("cube", (0, 0, 0), (1, 1, 1)),
    "B": ("cube", (0.5, 0, 0), (1, 1, 1)),
    "C": ("cube", (3, 0, 0), (1, 1, 1)),
    "D": ("cube", (4, 0, 0), (1, 1, 1)),
    "E": ("cube", (6, 0, 0), (1, 1, 1)),
    "F": ("cube", (6.25, 0.25, 0.25), (0.5, 0.5, 0.5)),
    "G": ("cube", (10, 1.6, 0), (3, 1, 1)),
    "H": ("cube", (12, 0, 0.9), (0.8, 3, 1)),
    "S1": ("ball", (20, 0, 0), (1, 1, 1)),
    "S2": ("ball", (18.5, 0, 0), (1, 1, 1)),
}


class TestFindBrepOverlaps(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        repo = Path(__file__).resolve().parents[3]
        Plug.Registry().RegisterPlugins(str(repo / "_build/schema/omniSolid/resources"))
        cls.temp = tempfile.TemporaryDirectory()
        cls.work = Path(cls.temp.name)
        sm.usd.export_brep(sm.create_box((0, 0, 0), 1, 1, 1), str(cls.work / "cube.usda"))
        ball = sm.create_sphere((0, 0, 0), 1.0)
        sm.rotate(ball, (0, 0, 0), (0, 0, 1), 90)  # seam from +x to +y, away from the lens
        sm.usd.export_brep(ball, str(cls.work / "ball.usda"))
        cls.stage = cls._write_stage("placements.usda", PLACEMENTS)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    @classmethod
    def _write_stage(cls, name, placements, instanceable=False, edit=None):
        stage = Usd.Stage.CreateNew(str(cls.work / name))
        for xform_name, (part, translate, scale) in placements.items():
            xform = UsdGeom.Xform.Define(stage, f"/World/{xform_name}")
            xform.AddTranslateOp().Set(Gf.Vec3d(*translate))
            xform.AddScaleOp().Set(Gf.Vec3f(*scale))
            solid = stage.DefinePrim(f"/World/{xform_name}/Solid")
            # Reference the parent of the BrepArray, so an instanceable Solid makes it an instance proxy.
            solid.GetReferences().AddReference(f"./{part}.usda", Sdf.Path("/World"))
            if instanceable:
                solid.SetInstanceable(True)
        if edit:
            edit(stage)
        stage.GetRootLayer().Save()
        return str(cls.work / name)

    @classmethod
    def _write_untyped_cube(cls):
        """cube_untyped.usda: the cube's BrepArray without the schema's type name."""
        untyped = Sdf.Layer.FindOrOpen(str(cls.work / "cube_untyped.usda"))
        if untyped:
            return
        untyped = Sdf.Layer.CreateNew(str(cls.work / "cube_untyped.usda"))
        untyped.TransferContent(Sdf.Layer.FindOrOpen(str(cls.work / "cube.usda")))
        paths = []
        untyped.Traverse(Sdf.Path.absoluteRootPath, paths.append)
        for path in paths:
            spec = untyped.GetPrimAtPath(path)
            if spec and spec.typeName == "BrepArray":
                spec.ClearInfo("typeName")
        untyped.Save()

    def _pairs(self, report):
        return {(o.path_a.split("/")[2], o.path_b.split("/")[2]): o for o in report.overlaps}

    def test_default(self):
        report = sm.usd.find_brep_overlaps_file(self.stage)
        self.assertEqual((report.brep_count, report.failed, report.skipped), (10, [], []))
        pairs = self._pairs(report)
        self.assertEqual(
            {key: o.relationship for key, o in pairs.items()},
            {
                ("A", "B"): "interpenetrating",
                ("C", "D"): "touching",
                ("E", "F"): "a_contains_b",
                ("G", "H"): "interpenetrating",
                ("S1", "S2"): "interpenetrating",
            },
        )
        self.assertEqual(pairs[("C", "D")].method, "exact")
        # Every exact check here agrees with the sampled relationship.
        self.assertFalse(any(o.inconsistent for o in pairs.values()))
        # The exact check measures the lens; sampled overlaps are not measured by default.
        self.assertAlmostEqual(pairs[("S1", "S2")].overlap_volume, LENS_VOLUME, places=5)
        self.assertIsNone(pairs[("A", "B")].overlap_volume)

    def test_overlap_volume(self):
        pairs = self._pairs(sm.usd.find_brep_overlaps_file(self.stage, overlap_volume=True))
        self.assertAlmostEqual(pairs[("A", "B")].overlap_volume, 0.5, places=6)
        self.assertAlmostEqual(pairs[("G", "H")].overlap_volume, 0.08, places=6)
        # F, a half-unit cube, is inside E: the overlap is all of F.
        self.assertEqual(pairs[("E", "F")].relationship, "a_contains_b")
        self.assertAlmostEqual(pairs[("E", "F")].overlap_volume, 0.125, places=6)

    def test_overlap_volume_as_a_part_lifts_off_a_wall(self):
        """A ball resting on a box's inner floor, then lifted clear of it: the overlap stays the ball's volume."""
        volumes = {}
        for lift in (0.0, 1.0):
            box_and_ball = {"Box": ("cube", (0, 0, 0), (4, 4, 4)), "Ball": ("ball", (2, 2, 1 + lift), (1, 1, 1))}
            stage = self._write_stage(f"ball_in_box_{lift}.usda", box_and_ball)
            [overlap] = sm.usd.find_brep_overlaps_file(stage, overlap_volume=True).overlaps
            volumes[overlap.relationship] = overlap.overlap_volume
        self.assertIn("interpenetrating", volumes)
        self.assertTrue({"a_contains_b", "b_contains_a"} & set(volumes))
        for volume in volumes.values():
            self.assertAlmostEqual(volume, 4 * math.pi / 3, places=3)

    def test_sampled_only(self):
        """Without the exact check, the lens no sample point reaches reads as touching."""
        pairs = self._pairs(sm.usd.find_brep_overlaps_file(self.stage, exact_check=False))
        self.assertEqual((pairs[("S1", "S2")].relationship, pairs[("S1", "S2")].method), ("touching", "sampled"))
        self.assertEqual(pairs[("G", "H")].relationship, "interpenetrating")

    def test_clearance(self):
        pairs = self._pairs(sm.usd.find_brep_overlaps_file(self.stage, clearance=1.6))
        separate = {key: o.distance for key, o in pairs.items() if o.relationship == "separate"}
        self.assertEqual(set(separate), {("B", "C"), ("D", "E"), ("D", "F")})
        self.assertAlmostEqual(separate[("B", "C")], 1.5, places=6)
        self.assertAlmostEqual(separate[("D", "E")], 1.0, places=6)
        self.assertAlmostEqual(separate[("D", "F")], 1.25, places=6)

    def test_brep_array_without_type_name(self):
        """A BrepArray written without the schema's type name is found by its brep:regionCount, as
        validate_geometry_file and tessellate_file find it."""
        self._write_untyped_cube()
        stage = self._write_stage("untyped.usda", {"A": ("cube_untyped", (0, 0, 0), (1, 1, 1)), "B": PLACEMENTS["B"]})
        report = sm.usd.find_brep_overlaps_file(stage)
        self.assertEqual((report.brep_count, report.failed, report.skipped), (2, [], []))
        self.assertEqual({key: o.relationship for key, o in self._pairs(report).items()},
                         {("A", "B"): "interpenetrating"})

    def test_duplicates_in_place(self):
        """A part copied in place overlaps its original, with or without the exact check."""
        for part in ("cube", "ball"):
            stage = self._write_stage(f"duplicate_{part}.usda", {name: (part, (0, 0, 0), (1, 1, 1)) for name in "AB"})
            for exact_check in (False, True):
                pairs = self._pairs(sm.usd.find_brep_overlaps_file(stage, exact_check=exact_check))
                self.assertEqual({key: o.relationship for key, o in pairs.items()}, {("A", "B"): "interpenetrating"})

    def test_hidden_prims_are_skipped(self):
        """Invisible, guide and proxy copies of A are skipped, with the reason, unless include_hidden is on.
        A BrepArray without the schema's type name is not a UsdGeomImageable, but inherits from its parents too."""
        self._write_untyped_cube()

        def hide(stage):
            UsdGeom.Imageable(stage.GetPrimAtPath("/World/B")).MakeInvisible()
            UsdGeom.Imageable(stage.GetPrimAtPath("/World/C")).CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdGeom.Imageable(stage.GetPrimAtPath("/World/D")).CreatePurposeAttr(UsdGeom.Tokens.proxy)

        for part in ("cube", "cube_untyped"):
            with self.subTest(part=part):
                placement = (part, (0, 0, 0), (1, 1, 1))
                stage = self._write_stage(f"hidden_{part}.usda", {name: placement for name in "ABCD"}, edit=hide)
                report = sm.usd.find_brep_overlaps_file(stage)
                self.assertEqual((report.brep_count, report.overlaps, report.failed), (1, [], []))
                self.assertEqual([tuple(s) for s in report.skipped],
                                 [("/World/B/Solid/Brep0", "invisible"), ("/World/C/Solid/Brep0", "guide purpose"),
                                  ("/World/D/Solid/Brep0", "proxy purpose")])
                report = sm.usd.find_brep_overlaps_file(stage, include_hidden=True)
                self.assertEqual((report.brep_count, len(report.overlaps), report.skipped), (4, 6, []))

    def test_instances_are_placements(self):
        """Two instance proxies of one part are tested against each other."""
        stage = self._write_stage("instances.usda", {k: PLACEMENTS[k] for k in ("A", "B")}, instanceable=True)
        report = sm.usd.find_brep_overlaps_file(stage)
        self.assertEqual(report.brep_count, 2)
        self.assertEqual([(o.path_a, o.path_b, o.relationship) for o in report.overlaps],
                         [("/World/A/Solid/Brep0", "/World/B/Solid/Brep0", "interpenetrating")])

    def test_any_affine_transform(self):
        """Mirrored, sheared and single-precision placements are applied: each pair overlaps by half a cube."""
        transforms = {
            "mirror": Gf.Matrix4d().SetScale(Gf.Vec3d(-1, 1, 1)),
            "shear": Gf.Matrix4d(1, 0, 0, 0, 0.5, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1),
            "rotation": Gf.Matrix4d(Gf.Matrix4f().SetRotate(Gf.Rotation(Gf.Vec3d(1, 2, 3), 37))),
        }
        path = str(self.work / "transforms.usda")
        stage = Usd.Stage.CreateNew(path)
        for i, (name, matrix) in enumerate(transforms.items()):
            for part, shift in (("A", 0), ("B", 0.5)):
                xform = UsdGeom.Xform.Define(stage, f"/World/{name}{part}")
                xform.AddTranslateOp(opSuffix="place").Set(Gf.Vec3d(10 * i, 0, 0))
                xform.AddTransformOp().Set(matrix)
                xform.AddTranslateOp().Set(Gf.Vec3d(shift, 0, 0))
                stage.DefinePrim(f"/World/{name}{part}/Solid").GetReferences().AddReference(
                    "./cube.usda", Sdf.Path("/World/Brep0"))
        stage.GetRootLayer().Save()
        report = sm.usd.find_brep_overlaps_file(path, overlap_volume=True)
        self.assertEqual((report.brep_count, report.skipped), (6, []))
        volumes = {o.path_a.split("/")[2]: o.overlap_volume for o in report.overlaps}
        self.assertEqual(set(volumes), {"mirrorA", "shearA", "rotationA"})
        for name, volume in volumes.items():
            self.assertAlmostEqual(volume, 0.5, places=5, msg=name)

    def test_point_instancer_prototypes_are_skipped(self):
        """PointInstancer instances are not placed. A prototype under the instancer is skipped; one elsewhere is drawn
        where it is, so it is tested there."""
        path = str(self.work / "instancer.usda")
        stage = Usd.Stage.CreateNew(path)
        instancer = UsdGeom.PointInstancer.Define(stage, "/World/Instancer")
        for prototype in ("/World/Instancer/Prototypes/Cube", "/World/Elsewhere/Cube"):
            stage.DefinePrim(prototype).GetReferences().AddReference("./cube.usda", Sdf.Path("/World/Brep0"))
        instancer.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Elsewhere")])
        instancer.CreateProtoIndicesAttr().Set([0])
        instancer.CreatePositionsAttr().Set([Gf.Vec3f(10, 0, 0)])
        stage.GetRootLayer().Save()
        report = sm.usd.find_brep_overlaps_file(path)
        self.assertEqual(report.brep_count, 1)
        self.assertEqual(report.skipped, [("/World/Instancer/Prototypes/Cube", "under a PointInstancer")])

    def test_non_manifold_overlap_is_measured(self):
        """An overlap with a non-manifold Brep (two cubes sharing an edge) has a volume, so it is not touching."""
        cube = lambda x, y: sm.create_box((x, y, 0), 1, 1, 1)
        non_manifold = sm.non_manifold_boolean(cube(0, 0), cube(1, 1), operation=sm.BooleanOp.UNION)
        path = str(self.work / "non_manifold.usda")
        sm.usd.export_breps([non_manifold, cube(0.5, 0.5)], path)
        [overlap] = sm.usd.find_brep_overlaps_file(path, overlap_volume=True).overlaps
        self.assertEqual((overlap.relationship, overlap.method), ("interpenetrating", "exact"))
        self.assertAlmostEqual(overlap.overlap_volume, 0.5, places=6)

    def test_small_overlap_of_large_breps(self):
        """A unit cube of overlap between two 1e5 x 1e5 x 1 plates is interpenetrating, though tiny beside them."""
        path = str(self.work / "plates.usda")
        plates = [sm.create_box((0, 0, 0), 1e5, 1e5, 1), sm.create_box((99999, 99999, 0), 1e5, 1e5, 1)]
        sm.usd.export_breps(plates, path)
        [overlap] = sm.usd.find_brep_overlaps_file(path, overlap_volume=True).overlaps
        self.assertEqual((overlap.relationship, overlap.method), ("interpenetrating", "exact"))
        self.assertAlmostEqual(overlap.overlap_volume, 1.0, places=6)

    def test_measuring_keeps_a_sampled_overlap(self):
        """Cubes overlapping by 5e-5 along each axis stay interpenetrating when the thin overlap is measured."""
        path = str(self.work / "shallow.usda")
        d = 1 - 5e-5
        sm.usd.export_breps([sm.create_box((0, 0, 0), 1, 1, 1), sm.create_box((d, d, d), 1, 1, 1)], path)
        for kwargs in ({}, {"overlap_volume": True}):
            [overlap] = sm.usd.find_brep_overlaps_file(path, **kwargs).overlaps
            self.assertEqual(overlap.relationship, "interpenetrating", kwargs)
        self.assertAlmostEqual(overlap.overlap_volume, 1.25e-13, delta=1e-17)

    def test_zero_volume_measurement_is_inconclusive(self):
        """At 2e-5 per axis, each cube's intersection tolerance, sampling finds an overlap; the Boolean measures zero.

        This pins a tolerance edge: at 1.9e-5 both read touching, at 2.1e-5 the Boolean measures the volume. A change
        to either tolerance can move it, so a failure here is not necessarily a regression.
        """
        path = str(self.work / "unmeasurable_overlap.usda")
        d = 1 - 2e-5
        sm.usd.export_breps([sm.create_box((0, 0, 0), 1, 1, 1), sm.create_box((d, d, d), 1, 1, 1)], path)
        [sampled] = sm.usd.find_brep_overlaps_file(path).overlaps
        [measured] = sm.usd.find_brep_overlaps_file(path, overlap_volume=True).overlaps
        self.assertEqual((sampled.relationship, sampled.method), ("interpenetrating", "sampled"))
        self.assertEqual((measured.relationship, measured.method),
                         ("interpenetrating", "sampled; volume check inconclusive (zero volume)"))
        self.assertIsNone(measured.overlap_volume)

    def test_malformed_member_reports_skipped_members(self):
        """A malformed member stops the import; the report says later members were skipped."""
        path = str(self.work / "malformed.usda")
        sm.usd.export_breps([sm.create_sphere((0, 0, 0), 1.0), sm.create_sphere((5, 0, 0), 1.0)], path)
        stage = Usd.Stage.Open(path)
        prim = stage.GetPrimAtPath("/World/Brep0")
        # Claim a NURBS first face with truncated metadata, as in usd_regression_test.cpp.
        prim.AddAppliedSchema("BrepSurfaceNurbAPI")
        prim.GetAttribute("face:surfaceType").Set(["BrepSurfaceNurbAPI", "BrepSurfaceSphereAPI"])
        prim.CreateAttribute("brep:surface:nurb:controlVertices", Sdf.ValueTypeNames.Point3dArray).Set([Gf.Vec3d(0)])
        for name in ("uKnots", "vKnots", "weights"):
            prim.CreateAttribute(f"brep:surface:nurb:{name}", Sdf.ValueTypeNames.DoubleArray).Set([])
        for name in ("uOrder", "vOrder", "uVertexCount", "vVertexCount"):
            prim.CreateAttribute(f"brep:surface:nurb:{name}", Sdf.ValueTypeNames.UIntArray).Set([])
        stage.Save()
        report = sm.usd.find_brep_overlaps_file(path)
        self.assertEqual(report.brep_count, 0)
        self.assertEqual(report.failed, [("/World/Brep0", "Brep 0 could not be imported; remaining Breps skipped")])

    def test_bad_input(self):
        with self.assertRaisesRegex(RuntimeError, "clearance"):
            sm.usd.find_brep_overlaps_file(self.stage, clearance=-1.0)
        with self.assertRaisesRegex(RuntimeError, "cannot open"):
            sm.usd.find_brep_overlaps_file(str(self.work / "missing.usda"))

    def test_threads(self):
        """Calls running at once on separate threads give the same pairs as one call alone."""
        def summary(report):
            return [(o.path_a, o.path_b, o.relationship, round(o.distance, 9),
                     None if o.overlap_volume is None else round(o.overlap_volume, 9)) for o in report.overlaps]

        expected = summary(sm.usd.find_brep_overlaps_file(self.stage, overlap_volume=True))
        for _ in range(3):
            results = [None] * 8
            def run(i):
                results[i] = summary(sm.usd.find_brep_overlaps_file(self.stage, overlap_volume=True))
            threads = [threading.Thread(target=run, args=(i,)) for i in range(len(results))]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            self.assertEqual(results, [expected] * len(results))


if __name__ == "__main__":
    unittest.main()
