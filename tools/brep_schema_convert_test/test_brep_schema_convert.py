# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for brep_schema_convert: BrepArray (old) <-> PrelimBrep (new) B-rep USD layers."""

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


def _package_root(start):
    """The repo root, or the root of the usd_brep package, which ships the tools without tools/."""
    for candidate in start.parents:
        tools = candidate / "tools" if (candidate / "tools" / "brep_schema_convert").is_dir() else candidate
        if (tools / "brep_schema_convert").is_dir() and (candidate / "TestFiles").is_dir():
            return candidate, tools
    raise RuntimeError(f"Could not locate brep_schema_convert and TestFiles above {start}")


REPO_ROOT, TOOLS_ROOT = _package_root(Path(__file__).resolve())
USD_ROOT = REPO_ROOT / "_build" / "target-deps" / "usd" / "release"
sys.path.insert(0, str(TOOLS_ROOT))
sys.path.insert(0, str(USD_ROOT / "lib" / "python"))
# On Windows, pxr finds its DLLs on PATH
os.environ["PATH"] = os.pathsep.join([str(USD_ROOT / "lib"), str(USD_ROOT / "bin"), os.environ.get("PATH", "")])

from brep_schema_convert import ConversionError, convert_file, convert_layer, enclosing_float_box  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdShade  # noqa: E402

PACKED = Path(__file__).resolve().parent / "packed_brep_array.usda"
MAIN_EXPORT = Path(__file__).resolve().parent / "cube_brep_array_main.usda"
TEST_FILES = REPO_ROOT / "TestFiles"
# PrelimBrep test files that cannot become BrepArray: missing/reversed extent or no double tolerance
NOT_OLD = {
    "test_wireEdgeTopology_absent.usda",
    "DefectiveCube.usda",
    "DefectiveExtents.usda",
    "Test_BA_005_Missing_brep_schema_attributes.usda",
    "Test_BA_020_Invalid_extent_structure__wrong_size.usda",
    "Test_BA_025_Invalid_extent_X_order_Xmax_less_than_Xmin.usda",
    "Test_BA_030_Invalid_extent_Y_order_Ymax_less_than_Ymin.usda",
    "Test_BA_035_Invalid_extent_Z_order_Zmax_less_than_Zmin.usda",
    "Test_BA_061_Invalid_brep_attribute_data_types.usda",
}


def _open(path):
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.TransferContent(Sdf.Layer.FindOrOpen(str(path)))
    return layer


class BrepSchemaConvertTest(unittest.TestCase):
    def test_enclosing_float_box_rounds_outward(self):
        lo, hi = enclosing_float_box((0.1, -0.1, 1.0), (0.2, 3e38, 1.0))
        self.assertLess(lo[0], 0.1)
        self.assertGreater(lo[1], -0.1 - 1e-8)
        self.assertGreater(hi[0], 0.2)
        self.assertEqual((lo[2], hi[2]), (1.0, 1.0))  # exact floats stay
        self.assertGreaterEqual(hi[1], 3e38)
        self.assertIsNone(enclosing_float_box((1, 0, 0), (0, 1, 1)))

    def test_packed_prim_becomes_xform_of_prelim_breps(self):
        layer = _open(PACKED)
        self.assertEqual(convert_layer(layer, "new"), [Sdf.Path("/World/Packed")])
        parent = layer.GetPrimAtPath("/World/Packed")
        self.assertEqual(parent.typeName, "Xform")
        self.assertEqual(set(parent.attributes.keys()), {"xformOp:translate", "xformOpOrder"})
        self.assertEqual(
            list(parent.relationships["material:binding"].targetPathList.prependedItems), ["/World/Looks/Red"]
        )
        self.assertEqual(list(parent.GetInfo("apiSchemas").prependedItems), ["MaterialBindingAPI"])
        self.assertEqual(list(parent.nameChildren.keys()), [f"Brep_{k}" for k in range(9)])
        brep_subsets, face_subsets = {1: [0], 5: [0], 8: [0]}, {0: [3], 1: [0, 1, 2], 5: [0], 6: [0], 7: [2]}
        for k, child in enumerate(parent.nameChildren):
            self.assertEqual(child.typeName, "PrelimBrep")
            self.assertEqual(child.attributes["brep:intersectTol3d"].typeName, Sdf.ValueTypeNames.Double)
            self.assertNotIn("brep:regionCount", child.attributes)
            self.assertEqual(len(child.attributes["extent"].default), 2)
            self.assertTrue(child.attributes["doubleSided"].default)
            self.assertEqual(child.GetInfo("customData"), {"source": "packed test"})
            # Import reads only a Brep prim's own binding, so each child needs the prim's
            binding = child.relationships["material:binding"].targetPathList.prependedItems
            self.assertEqual(list(binding), ["/World/Looks/Red"])
            self.assertIn("MaterialBindingAPI", child.GetInfo("apiSchemas").prependedItems)
            subsets = {s.name: list(s.attributes["indices"].default) for s in child.nameChildren}
            self.assertEqual(subsets.get("subset_0"), brep_subsets.get(k))
            self.assertEqual(subsets.get("subset_1"), face_subsets.get(k))

        # Brep 0 is the PrelimBrep test file, which has no extent and no wire edge arrays
        source = _open(TEST_FILES / "usd_TestFiles/test_wireEdgeTopology_absent.usda")
        child, expected = parent.nameChildren["Brep_0"], source.GetPrimAtPath("/World/Cylinder")
        brep_attrs = set(expected.attributes.keys()) - {"extent"}
        wire_attrs = {"wireEdge:curveType", "wireEdge:range", "wireEdge:vertexIndices"}
        self.assertEqual(
            brep_attrs | wire_attrs, set(child.attributes.keys()) - {"extent", "doubleSided", "primvars:displayColor"}
        )
        self.assertFalse(any(child.attributes[name].default for name in wire_attrs))
        for name in brep_attrs:
            self.assertEqual(child.attributes[name].default, expected.attributes[name].default, name)
        # Brep 8 comes last, so its indices must be rebased
        wire = parent.nameChildren["Brep_8"]
        self.assertEqual(list(wire.attributes["wireEdge:vertexIndices"].default), [Gf.Vec2i(0, 1), Gf.Vec2i(1, 2)])
        self.assertEqual(len(wire.attributes["brep:vertexPoint:point:position"].default), 3)
        self.assertEqual(
            list(wire.GetInfo("apiSchemas").prependedItems),
            ["BrepPointAPI:vertexPoint", "BrepCurve3dLineAPI:wireEdge3dLine", "MaterialBindingAPI"],
        )
        point = parent.nameChildren["Brep_4"]
        self.assertEqual(
            list(point.GetInfo("apiSchemas").prependedItems), ["BrepPointAPI:shellPoint", "MaterialBindingAPI"]
        )
        self.assertEqual(list(point.attributes["brep:shellPoint:point:position"].default), [Gf.Vec3d(4, 5, 6)])

        # Back to old, each Brep stays in its own prim
        self.assertEqual(len(convert_layer(layer, "old")), 9)
        self.assertEqual(list(layer.GetPrimAtPath("/World/Packed/Brep_8").attributes["brep:regionCount"].default), [1])

    def test_file_written_by_main_export_breps(self):
        # Two cubes as export_breps on main writes them: 9999999 in loop:vertexIndex, a brep subset per cube
        layer = _open(MAIN_EXPORT)
        convert_layer(layer, "new")
        parent = layer.GetPrimAtPath("/World/brepArray")
        self.assertEqual(list(parent.nameChildren.keys()), ["Brep_0", "Brep_1"])
        for k, child in enumerate(parent.nameChildren):
            self.assertEqual(list(child.attributes["faceuse:faceIndex"].default), [5, 4, 2, 0, 3, 1, 5, 1, 4, 0, 3, 2])
            self.assertEqual(set(child.attributes["loop:vertexIndex"].default), {9999999})
            self.assertEqual(len(child.attributes["brep:vertexPoint:point:position"].default), 8)
            self.assertEqual(max(i for pair in child.attributes["edge:vertexIndices"].default for i in pair), 7)
            self.assertEqual(list(child.nameChildren[f"subset_{k}"].attributes["indices"].default), [0])
            self.assertEqual(len(child.nameChildren), 1)

    def test_packed_prim_that_cannot_be_split_safely_is_refused(self):
        def reference(prim):
            prim.referenceList.Prepend(Sdf.Reference("./other.usda", "/World"))

        def vertex_color(prim):
            prim.attributes["primvars:displayColor"].SetInfo("interpolation", "vertex")

        def child_named_brep_0(prim):
            Sdf.PrimSpec(prim, "Brep_0", Sdf.SpecifierDef, "Mesh")

        def time_samples(prim):
            attr = prim.attributes["face:trimType"]
            prim.layer.SetTimeSample(attr.path, 1.0, attr.default)

        def extent_time_sample(prim):
            attr = prim.attributes["extent"]
            prim.layer.SetTimeSample(attr.path, 1.0, attr.default)

        def extent_connection(prim):
            prim.attributes["extent"].connectionPathList.Prepend(Sdf.Path("/World/Other.extent"))

        def extent_blocked(prim):
            prim.attributes["extent"].default = Sdf.ValueBlock()

        def missing_face_range(prim):
            prim.RemoveProperty(prim.attributes["face:range"])

        def connected_primvar(prim):
            palette = Sdf.PrimSpec(prim, "Palette", Sdf.SpecifierDef, "Scope")
            colors = Sdf.AttributeSpec(palette, "colors", Sdf.ValueTypeNames.Color3fArray)
            colors.default = [Gf.Vec3f(0.1, 0.2, 0.3)]
            prim.attributes["primvars:displayColor"].connectionPathList.Prepend(colors.path)

        cases = (
            (reference, "has composition arcs \\(references\\)"),
            (vertex_color, "primvars:displayColor is not constant"),
            (child_named_brep_0, "already has a child named Brep_<k>"),
            (time_samples, "face:trimType has time samples"),
            (extent_time_sample, "extent has time samples"),
            (extent_connection, "extent has time samples, connections or no default value"),
            (extent_blocked, "extent is blocked"),
            (missing_face_range, "missing face:range"),
            (connected_primvar, "primvars:displayColor has connections"),
        )
        for change, message in cases:
            with self.subTest(change.__name__):
                layer = _open(PACKED)
                change(layer.GetPrimAtPath("/World/Packed"))
                before = layer.ExportToString()
                with self.assertRaisesRegex(ConversionError, "/World/Packed: " + message):
                    convert_layer(layer, "new")
                self.assertEqual(layer.ExportToString(), before)  # refused before any edit

    def test_blocked_value_is_refused_naming_the_prim(self):
        layer = _open(PACKED)
        layer.GetAttributeAtPath("/World/Packed.brep:regionCount").default = Sdf.ValueBlock()
        with self.assertRaisesRegex(ConversionError, "/World/Packed: brep:regionCount is blocked"):
            convert_layer(layer, "new")

    def test_packed_prim_with_index_into_another_brep_is_refused(self):
        layer = _open(PACKED)
        attr = layer.GetAttributeAtPath("/World/Packed.faceuse:faceIndex")
        attr.default = list(attr.default)[:-1] + [0]  # Brep 7's last faceuse uses Brep 0's first face
        before = layer.ExportToString()
        with self.assertRaisesRegex(ConversionError, "/World/Packed: faceuse:faceIndex value 0 is not an index"):
            convert_layer(layer, "new")
        self.assertEqual(layer.ExportToString(), before)

    def test_convert_layer_is_atomic_on_error(self):
        # Single-Brep prim failing on brep:extent after brep:intersectTol3d is read
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        convert_layer(layer, "old")
        layer.GetAttributeAtPath("/World/Cube.brep:extent").default = [Gf.Vec3d(0, 0, 0)]
        before = layer.ExportToString()
        with self.assertRaisesRegex(ConversionError, "/World/Cube: brep:extent must hold two corners"):
            convert_layer(layer, "new")
        self.assertEqual(layer.ExportToString(), before)

        # Multi-prim layer where the first prim succeeds and the second fails
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        convert_layer(layer, "old")
        Sdf.CopySpec(layer, "/World/Cube", layer, "/World/CubeBad")
        layer.GetAttributeAtPath("/World/CubeBad.brep:extent").default = [Gf.Vec3d(0, 0, 0)]
        before = layer.ExportToString()
        with self.assertRaisesRegex(ConversionError, "/World/CubeBad: brep:extent must hold two corners"):
            convert_layer(layer, "new")
        self.assertEqual(layer.ExportToString(), before)

    def test_packed_prim_with_unaccounted_values_is_refused(self):
        layer = _open(PACKED)
        attr = layer.GetAttributeAtPath("/World/Packed.face:trimType")
        attr.default = list(attr.default) + ["general"]
        with self.assertRaisesRegex(ConversionError, "face:trimType has 19 values but its 9 Breps account for 18"):
            convert_layer(layer, "new")

    def test_packed_prim_with_unknown_value_type_is_refused(self):
        layer = Sdf.Layer.CreateAnonymous(".usda")
        layer.ImportFromString(PACKED.read_text().replace("int2[] edge:vertexIndices", "uint2[] edge:vertexIndices"))
        with self.assertRaisesRegex(ConversionError, "/World/Packed: edge:vertexIndices has unknown type uint2"):
            convert_layer(layer, "new")

    def test_packed_prim_with_unknown_geometry_token_or_odd_faceuses_is_refused(self):
        for attr_name, bad_token in (
            ("edge:curveType", "InvalidCurve"),
            ("wireEdge:curveType", "InvalidWireCurve"),
            ("face:surfaceType", "InvalidSurface"),
        ):
            with self.subTest(attr_name):
                layer = _open(PACKED)
                attr = layer.GetAttributeAtPath(f"/World/Packed.{attr_name}")
                attr.default = [bad_token] + list(attr.default)[1:]
                with self.assertRaisesRegex(ConversionError, f"/World/Packed: unknown {attr_name} token"):
                    convert_layer(layer, "new")

        with self.subTest("odd faceuses"):
            layer = _open(PACKED)
            attr = layer.GetAttributeAtPath("/World/Packed.shell:faceuseCount")
            counts = list(attr.default)
            counts[0] -= 1  # Brep 0 (shells 0..1): 7 faceuses
            counts[2] += 1  # Brep 1 (shells 2..3): 13 faceuses
            attr.default = counts
            with self.assertRaisesRegex(ConversionError, "/World/Packed: Brep 0 has an odd number of faceuses"):
                convert_layer(layer, "new")

    def test_packed_prim_copies_indexed_constant_primvar(self):
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        values = Sdf.AttributeSpec(prim, "primvars:tag", Sdf.ValueTypeNames.TokenArray)
        values.default = ["a", "b"]
        values.SetInfo("interpolation", "constant")
        # The indices have no interpolation of their own, which reads as the fallback, constant
        Sdf.AttributeSpec(prim, "primvars:tag:indices", Sdf.ValueTypeNames.IntArray).default = [1]
        convert_layer(layer, "new")
        child = layer.GetPrimAtPath("/World/Packed/Brep_3")
        self.assertEqual(child.attributes["primvars:tag"].GetInfo("interpolation"), "constant")
        self.assertEqual(list(child.attributes["primvars:tag:indices"].default), [1])

    def test_packed_prim_keeps_deleted_api_deleted(self):
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        apis = prim.GetInfo("apiSchemas")
        prepended = [i for i in apis.prependedItems if i != "BrepSurfaceTorusAPI"]
        apis = Sdf.TokenListOp.Create(prependedItems=prepended, deletedItems=["BrepSurfaceTorusAPI"])
        prim.SetInfo("apiSchemas", apis)
        convert_layer(layer, "new")
        for child in prim.nameChildren:
            self.assertNotIn("BrepSurfaceTorusAPI", child.GetInfo("apiSchemas").prependedItems, child.name)

    def test_packed_prim_preserves_nested_material_targets(self):
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        looks = Sdf.PrimSpec(prim, "TestLooks", Sdf.SpecifierDef, "Scope")
        paint = Sdf.PrimSpec(looks, "Paint", Sdf.SpecifierDef, "Material")
        rel = prim.relationships["material:binding"]
        rel.targetPathList.ClearEdits()
        rel.targetPathList.explicitItems = [paint.path]
        rel.SetInfo("bindMaterialAs", "weakerThanDescendants")
        rel.SetInfo("customData", {"note": "preserve"})

        convert_layer(layer, "new")
        stage = Usd.Stage.Open(layer)
        self.assertTrue(stage.GetPrimAtPath(paint.path).IsValid())
        for k in range(9):
            child_path = Sdf.Path(f"/World/Packed/Brep_{k}")
            child_spec = layer.GetPrimAtPath(child_path)
            child_rel = child_spec.relationships["material:binding"]
            self.assertEqual(list(child_rel.targetPathList.explicitItems), [paint.path])
            self.assertEqual(child_rel.GetInfo("bindMaterialAs"), "weakerThanDescendants")
            self.assertEqual(child_rel.GetInfo("customData"), {"note": "preserve"})
            bound, binding_rel = UsdShade.MaterialBindingAPI(stage.GetPrimAtPath(child_path)).ComputeBoundMaterial()
            self.assertEqual(bound.GetPath(), paint.path, child_path)
            self.assertEqual(binding_rel.GetPrim().GetPath(), child_path)

    def test_packed_prim_preserves_add_api_schemas(self):
        prepended_layer = _open(PACKED)
        added_layer = _open(PACKED)
        added_prim = added_layer.GetPrimAtPath("/World/Packed")
        items = list(added_prim.GetInfo("apiSchemas").prependedItems)
        op = Sdf.TokenListOp()
        op.addedItems = items
        op.deletedItems = ["CustomDeletedAPI"]
        op.orderedItems = ["CustomOrderedAPI"]
        added_prim.SetInfo("apiSchemas", op)

        # Before conversion, USD reports the same applied schemas for add and prepend
        before_added = Usd.Stage.Open(added_layer)
        before_prepended = Usd.Stage.Open(prepended_layer)
        self.assertEqual(
            before_added.GetPrimAtPath("/World/Packed").GetAppliedSchemas(),
            before_prepended.GetPrimAtPath("/World/Packed").GetAppliedSchemas(),
        )
        del before_added, before_prepended

        convert_layer(prepended_layer, "new")
        convert_layer(added_layer, "new")

        # Each child gets the exact same applied schemas as with prepend
        prepended_stage = Usd.Stage.Open(prepended_layer)
        added_stage = Usd.Stage.Open(added_layer)
        for k in range(9):
            path = Sdf.Path(f"/World/Packed/Brep_{k}")
            self.assertEqual(
                added_stage.GetPrimAtPath(path).GetAppliedSchemas(),
                prepended_stage.GetPrimAtPath(path).GetAppliedSchemas(),
                path,
            )
        self.assertGreater(len(added_stage.GetPrimAtPath("/World/Packed/Brep_0").GetAppliedSchemas()), 0)

        # Unrelated list-op entries survive on the Xform
        kept = added_layer.GetPrimAtPath("/World/Packed").GetInfo("apiSchemas")
        self.assertEqual(list(kept.addedItems), ["MaterialBindingAPI"])
        self.assertEqual(list(kept.deletedItems), ["CustomDeletedAPI"])
        self.assertEqual(list(kept.orderedItems), ["CustomOrderedAPI"])

    def test_packed_prim_accepts_absent_extent_and_absent_optional_groups(self):
        # Absent extent on packed prim is accepted (children still get extent from brep:extent)
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        prim.RemoveProperty(prim.attributes["extent"])
        self.assertEqual(convert_layer(layer, "new"), [Sdf.Path("/World/Packed")])
        self.assertNotIn("extent", layer.GetPrimAtPath("/World/Packed").attributes)
        self.assertEqual(len(layer.GetAttributeAtPath("/World/Packed/Brep_0.extent").default), 2)

        # Absent wireEdge topology (when shell:wireEdgeCount is all zeros) and absent UV trims are accepted
        layer = _open(MAIN_EXPORT)
        prim = layer.GetPrimAtPath("/World/brepArray")
        for name in ("wireEdge:curveType", "wireEdge:range", "wireEdge:vertexIndices"):
            prim.RemoveProperty(prim.attributes[name])
        self.assertEqual(convert_layer(layer, "new"), [Sdf.Path("/World/brepArray")])

        # Missing required geometry array for a present domain is refused atomically
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        prim.RemoveProperty(prim.attributes["brep:surface:plane:origin"])
        before = layer.ExportToString()
        with self.assertRaisesRegex(ConversionError, "/World/Packed: missing brep:surface:plane:origin"):
            convert_layer(layer, "new")
        self.assertEqual(layer.ExportToString(), before)

    def test_packed_prim_moves_subset_family_type_with_its_subsets(self):
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        family = "subsetFamily:materialBind:familyType"
        Sdf.AttributeSpec(prim, family, Sdf.ValueTypeNames.Token, Sdf.VariabilityUniform).default = "nonOverlapping"
        convert_layer(layer, "new")
        self.assertNotIn(family, prim.attributes)
        for child in prim.nameChildren:
            expected = "nonOverlapping" if child.nameChildren else None
            attr = child.attributes.get(family)
            self.assertEqual(attr.default if attr else None, expected, child.name)

    def test_packed_subset_without_element_type_is_a_face_subset(self):
        layer = _open(PACKED)
        subset = layer.GetPrimAtPath("/World/Packed/subset_1")
        subset.RemoveProperty(subset.attributes["elementType"])
        convert_layer(layer, "new")
        self.assertEqual(list(layer.GetAttributeAtPath("/World/Packed/Brep_7/subset_1.indices").default), [2])

    def test_packed_prim_without_tolerance_is_refused(self):
        layer = _open(PACKED)
        prim = layer.GetPrimAtPath("/World/Packed")
        prim.RemoveProperty(prim.attributes["brep:intersectTol3d"])
        with self.assertRaisesRegex(ConversionError, "/World/Packed: needs brep:intersectTol3d"):
            convert_layer(layer, "new")

    def test_in_place_usdc(self):  # on Windows, fails if the input is still memory-mapped when it is replaced
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "packed.usdc"
            self.assertTrue(_open(PACKED).Export(str(path)))
            convert_file(path, path, "new")
            written = Sdf.Layer.OpenAsAnonymous(str(path))
            self.assertEqual(written.GetPrimAtPath("/World/Packed/Brep_8").typeName, "PrelimBrep")
            del written

    def test_unreadable_input_and_unwritable_output_are_conversion_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.usda"
            bad.write_text("#usda 1.0\ndef BrepArray {\n")
            with self.assertRaisesRegex(ConversionError, "cannot open"):
                convert_file(bad, Path(tmp) / "out.usda", "new")
            with self.assertRaisesRegex(ConversionError, "cannot write"):  # its directory would be a file
                convert_file(PACKED, bad / "out.usda", "new")

    def test_in_place_text_usd_stays_text(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("packed.usd", "packed.USD"):
                with self.subTest(name):
                    path = Path(tmp) / name
                    path.write_text(PACKED.read_text())
                    convert_file(path, path, "new")
                    self.assertTrue(path.read_bytes().startswith(b"#usda"))

    def test_single_brep_refuses_bad_other_attrs_and_extent_types(self):
        # Time-sampled or blocked non-header B-rep attribute on a one-Brep prim
        for to in ("new", "old"):
            with self.subTest(f"blocked face:loopCount -> {to}"):
                layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
                if to == "new":
                    convert_layer(layer, "old")
                layer.GetAttributeAtPath("/World/Cube.face:loopCount").default = Sdf.ValueBlock()
                with self.assertRaisesRegex(ConversionError, "/World/Cube: face:loopCount is blocked"):
                    convert_layer(layer, to)

        # Wrong element type on brep:extent (--to new) and extent (--to old) raises ConversionError, not TypeError
        with self.subTest("double[] brep:extent"):
            layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
            convert_layer(layer, "old")
            prim = layer.GetPrimAtPath("/World/Cube")
            prim.RemoveProperty(prim.attributes["brep:extent"])
            Sdf.AttributeSpec(prim, "brep:extent", Sdf.ValueTypeNames.DoubleArray).default = [0.0, 1.0]
            with self.assertRaisesRegex(ConversionError, "/World/Cube: brep:extent must hold two corners"):
                convert_layer(layer, "new")

        with self.subTest("double[] extent"):
            layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
            prim = layer.GetPrimAtPath("/World/Cube")
            prim.RemoveProperty(prim.attributes["extent"])
            Sdf.AttributeSpec(prim, "extent", Sdf.ValueTypeNames.DoubleArray).default = [0.0, 1.0]
            with self.assertRaisesRegex(ConversionError, "/World/Cube: extent must hold two corners"):
                convert_layer(layer, "old")

    def test_test_files_round_trip_through_old(self):
        files = [p for p in TEST_FILES.rglob("*.usda") if "def PrelimBrep" in p.read_text(errors="ignore")]
        self.assertGreater(len(files), 100)
        for path in files:
            with self.subTest(path.name):
                layer = _open(path)
                before = layer.ExportToString()
                if path.name in NOT_OLD:
                    self.assertRaises(ConversionError, convert_layer, layer, "old")
                    continue
                self.assertTrue(convert_layer(layer, "old"))
                self.assertNotIn("def PrelimBrep", layer.ExportToString())
                convert_layer(layer, "new")
                after = layer.ExportToString()
                if path.name == "Test_BA_145_Invalid_face_range_values.usda":  # holds NaN, which is never equal
                    before, after = before.replace("nan", ""), after.replace("nan", "")
                self.assertEqual(before, after)

    def test_single_prim_extent_is_widened_to_hold_brep_extent(self):
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        convert_layer(layer, "old")
        prim = layer.GetPrimAtPath("/World/Cube")
        lo, hi = Gf.Vec3d(0.1, 0.1, 0.1), Gf.Vec3d(1.3, 1.3, 1.3)
        prim.attributes["brep:extent"].default = [lo, hi]
        prim.attributes["extent"].default = [Gf.Vec3f(lo), Gf.Vec3f(hi)]  # rounded to nearest: 0.1f > 0.1, 1.3f < 1.3
        convert_layer(layer, "new")
        self.assertEqual(list(prim.attributes["extent"].default), enclosing_float_box(lo, hi))
        self.assertEqual(prim.attributes["brep:intersectTol3d"].typeName, Sdf.ValueTypeNames.Double)
        self.assertNotIn("brep:extent", prim.attributes)

    def test_prims_already_converted_are_unchanged(self):
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        before = layer.ExportToString()
        self.assertEqual(convert_layer(layer, "new"), [])
        self.assertEqual(layer.ExportToString(), before)

    def test_to_old_without_extent_names_the_prim(self):
        layer = _open(TEST_FILES / "usd_TestFiles/test_wireEdgeTopology_absent.usda")
        with self.assertRaisesRegex(ConversionError, "/World/Cylinder: needs an extent"):
            convert_layer(layer, "old")

    def test_to_old_rejects_reversed_extent_corners_and_allows_equal_corners(self):
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        prim = layer.GetPrimAtPath("/World/Cube")
        prim.attributes["extent"].default = [Gf.Vec3f(1.0, 1.0, 1.0), Gf.Vec3f(0.0, 1.0, 1.0)]
        with self.assertRaisesRegex(ConversionError, "extent corners are reversed"):
            convert_layer(layer, "old")

        prim.attributes["extent"].default = [Gf.Vec3f(1.0, 1.0, 1.0), Gf.Vec3f(1.0, 1.0, 1.0)]
        self.assertEqual(convert_layer(layer, "old"), [Sdf.Path("/World/Cube")])
        self.assertEqual(
            list(prim.attributes["brep:extent"].default),
            [Gf.Vec3d(1.0, 1.0, 1.0), Gf.Vec3d(1.0, 1.0, 1.0)],
        )

    def test_cli_writes_output_and_leaves_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "packed.usdc"
            cli = [sys.executable, "-m", "brep_schema_convert", "--to"]
            env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
            run = subprocess.run(
                cli + ["new", str(PACKED), str(out)], capture_output=True, text=True, env=env, check=False
            )
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertIn("def BrepArray", PACKED.read_text())
            written = Sdf.Layer.FindOrOpen(str(out))
            self.assertEqual(written.GetPrimAtPath("/World/Packed/Brep_8").typeName, "PrelimBrep")
            del written  # on Windows the open .usdc stops the directory from being removed

            bad = Path(tmp) / "bad.usda"
            source = TEST_FILES / "usd_TestFiles/test_wireEdgeTopology_absent.usda"
            run = subprocess.run(
                cli + ["old", str(source), str(bad)], capture_output=True, text=True, env=env, check=False
            )
            self.assertEqual(run.returncode, 1)
            self.assertIn("error: /World/Cylinder", run.stderr)
            self.assertFalse(bad.exists())

    def test_output_elsewhere_keeps_relative_asset_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, output = Path(tmp) / "in" / "packed.usda", Path(tmp) / "out" / "deeper" / "packed.usda"
            source.parent.mkdir()
            output.parent.mkdir(parents=True)
            (source.parent / "textures").mkdir()
            (source.parent / "textures" / "red.png").write_bytes(b"")
            layer = _open(PACKED)
            layer.subLayerPaths.append("./looks.usda")
            looks = layer.GetPrimAtPath("/World/Looks")
            # Search paths: one found next to the layer, one left to the search path
            for name, path in (("found", "textures/red.png"), ("searched", "textures/blue.png")):
                Sdf.AttributeSpec(looks, name, Sdf.ValueTypeNames.Asset).default = Sdf.AssetPath(path)
            # Empty entries in an asset[] stay so others keep their positions; all-empty and blocked ones stay too
            tiles = Sdf.AttributeSpec(looks, "tiles", Sdf.ValueTypeNames.AssetArray)
            tiles.default = [Sdf.AssetPath("./t0.png"), Sdf.AssetPath(""), Sdf.AssetPath("./t2.png")]
            layer.SetTimeSample(tiles.path, 1.0, [Sdf.AssetPath(""), Sdf.AssetPath("./t1.png")])
            layer.SetTimeSample(tiles.path, 2.0, Sdf.ValueBlock())
            empty_tiles = Sdf.AttributeSpec(looks, "emptyTiles", Sdf.ValueTypeNames.AssetArray)
            empty_tiles.default = [Sdf.AssetPath(""), Sdf.AssetPath("")]
            layer.SetTimeSample(empty_tiles.path, 1.0, [Sdf.AssetPath("")])
            blocked_tiles = Sdf.AttributeSpec(looks, "blockedTiles", Sdf.ValueTypeNames.AssetArray)
            blocked_tiles.default = Sdf.ValueBlock()
            layer.Export(str(source))
            convert_file(source, output, "new")
            written = Sdf.Layer.FindOrOpen(str(output))
            self.assertEqual(list(written.subLayerPaths), ["../../in/looks.usda"])
            self.assertEqual(written.GetAttributeAtPath("/World/Looks.found").default.path, "../../in/textures/red.png")
            self.assertEqual(written.GetAttributeAtPath("/World/Looks.searched").default.path, "textures/blue.png")
            tiles = [a.path for a in written.GetAttributeAtPath("/World/Looks.tiles").default]
            self.assertEqual(tiles, ["../../in/t0.png", "", "../../in/t2.png"])
            sample = [a.path for a in written.QueryTimeSample("/World/Looks.tiles", 1.0)]
            self.assertEqual(sample, ["", "../../in/t1.png"])
            self.assertIsInstance(written.QueryTimeSample("/World/Looks.tiles", 2.0), Sdf.ValueBlock)
            self.assertEqual([a.path for a in written.GetAttributeAtPath("/World/Looks.emptyTiles").default], ["", ""])
            self.assertEqual([a.path for a in written.QueryTimeSample("/World/Looks.emptyTiles", 1.0)], [""])
            self.assertIsInstance(written.GetAttributeAtPath("/World/Looks.blockedTiles").default, Sdf.ValueBlock)
            del written

            convert_file(source, source, "new")  # in place, they stay as they are
            written = Sdf.Layer.FindOrOpen(str(source))
            written.Reload()
            self.assertEqual(list(written.subLayerPaths), ["./looks.usda"])
            del written

    def test_enclosing_float_box_and_corners_reject_non_finite(self):
        self.assertIsNone(enclosing_float_box((float("nan"), 0.0, 0.0), (1.0, 1.0, 1.0)))
        self.assertIsNone(enclosing_float_box((0.0, 0.0, 0.0), (1.0, float("nan"), 1.0)))

        for bad_val in (float("nan"), float("inf")):
            with self.subTest(bad_val=bad_val):
                layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
                convert_layer(layer, "old")
                prim = layer.GetPrimAtPath("/World/Cube")
                prim.attributes["brep:extent"].default = [Gf.Vec3d(bad_val, 0.0, 0.0), Gf.Vec3d(1.0, 1.0, 1.0)]
                with self.assertRaisesRegex(ConversionError, "must hold two corners of 3 finite numbers"):
                    convert_layer(layer, "new")

    def test_to_old_empty_prelim_brep_with_empty_region_count(self):
        layer = Sdf.Layer.CreateAnonymous(".usda")
        layer.ImportFromString('#usda 1.0\ndef PrelimBrep "Empty" {\n  token[] region:type = []\n  uint[] brep:regionCount = []\n}\n')
        self.assertEqual(convert_layer(layer, "old"), [Sdf.Path("/Empty")])
        prim = layer.GetPrimAtPath("/Empty")
        self.assertEqual(prim.typeName, "BrepArray")
        self.assertEqual(list(prim.attributes["brep:regionCount"].default), [])

    def test_single_brep_rejects_non_array_brep_attribute(self):
        layer = _open(TEST_FILES / "usd_validator_TestFiles/Cube.usda")
        convert_layer(layer, "old")
        prim = layer.GetPrimAtPath("/World/Cube")
        prim.RemoveProperty(prim.attributes["brep:extent"])
        Sdf.AttributeSpec(prim, "brep:extent", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(0.0, 0.0, 0.0)
        with self.assertRaisesRegex(ConversionError, "has B-rep attributes that are not arrays"):
            convert_layer(layer, "new")

    def test_in_place_noop_does_not_rewrite_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "cube.usda"
            original = '#usda 1.0\n# keep this comment\ndef PrelimBrep "Empty" {}\n'
            path.write_text(original)
            self.assertEqual(convert_file(path, path, "new"), [])
            self.assertEqual(path.read_text(), original)

    def test_output_elsewhere_rebases_udim_asset_paths_with_tiles(self):
        with tempfile.TemporaryDirectory() as tmp:
            in_dir, out_dir = Path(tmp) / "in", Path(tmp) / "out"
            tex_dir = in_dir / "textures"
            tex_dir.mkdir(parents=True)
            out_dir.mkdir()
            (tex_dir / "albedo.1001.exr").write_bytes(b"")
            source = in_dir / "model.usda"
            layer = _open(PACKED)
            prim = layer.GetPrimAtPath("/World/Packed")
            Sdf.AttributeSpec(prim, "inputs:file", Sdf.ValueTypeNames.Asset).default = Sdf.AssetPath(
                "textures/albedo.<UDIM>.exr"
            )
            Sdf.AttributeSpec(prim, "inputs:missing", Sdf.ValueTypeNames.Asset).default = Sdf.AssetPath(
                "textures/missing.<UDIM>.exr"
            )
            layer.Export(str(source))

            output = out_dir / "model.usda"
            convert_file(source, output, "new")
            written = Sdf.Layer.FindOrOpen(str(output))
            written.Reload()
            written_prim = written.GetPrimAtPath("/World/Packed")
            self.assertEqual(written_prim.attributes["inputs:file"].default.path, "../in/textures/albedo.<UDIM>.exr")
            self.assertEqual(written_prim.attributes["inputs:missing"].default.path, "textures/missing.<UDIM>.exr")
            del written

    def test_convert_file_preserves_unsaved_edits_in_other_open_usdc_layers(self):
        with tempfile.TemporaryDirectory() as tmp:
            other_path = Path(tmp) / "other.usdc"
            other = Sdf.Layer.CreateNew(str(other_path))
            Sdf.CreatePrimInLayer(other, "/Original")
            other.Save()
            del other

            host_layer = Sdf.Layer.FindOrOpen(str(other_path))
            Sdf.CreatePrimInLayer(host_layer, "/UnsavedEdit")
            self.assertTrue(host_layer.dirty)

            target = Path(tmp) / "packed.usdc"
            _open(PACKED).Export(str(target))
            convert_file(target, target, "new")

            self.assertTrue(host_layer.dirty)
            self.assertIsNotNone(host_layer.GetPrimAtPath("/UnsavedEdit"))
            del host_layer

if __name__ == "__main__":
    unittest.main()
