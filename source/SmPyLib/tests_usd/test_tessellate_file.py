# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import os
import tempfile
import unittest
from pathlib import Path

if os.name == "nt":
    dll_directories = [
        os.add_dll_directory(os.path.abspath(p)) for p in os.environ["PATH"].split(os.pathsep) if os.path.isdir(p)
    ]

import _omni_solid as sm
from pxr import Plug, Usd, UsdGeom, UsdShade


class TestUsdTessellateFile(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.repo = Path(__file__).resolve().parents[3]
        Plug.Registry().RegisterPlugins(str(cls.repo / "_build/schema/omniSolid/resources"))

    def test_face_materials_resolve_on_the_mesh(self):
        # Faces 0-2 of the cube are brown and 3-5 green. A renderer finds a subset's material only
        # through UsdShade's material-bind subsets, so each must resolve there.
        with tempfile.TemporaryDirectory() as temp:
            output = os.path.join(temp, "out.usda")
            sm.usd.tessellate_file(str(self.repo / "TestFiles/usd_validator_TestFiles/CubeAllMaterials.usda"), output)
            stage = Usd.Stage.Open(output)
            mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/tess_0_0"))
            triangles = {}
            for subset in UsdShade.MaterialBindingAPI(mesh).GetMaterialBindSubsets():
                material = UsdShade.MaterialBindingAPI(subset.GetPrim()).ComputeBoundMaterial()[0]
                triangles[material.GetPath().name] = sorted(subset.GetIndicesAttr().Get())
            self.assertEqual(sorted(triangles), ["ABS_Hard_Leather_Brown", "ABS_Hard_Leather_Deep_Green"])
            self.assertEqual(sorted(sum(triangles.values(), [])), list(range(len(mesh.GetFaceVertexCountsAttr().Get()))))
            self.assertEqual([len(t) for t in triangles.values()], [6, 6])


if __name__ == "__main__":
    unittest.main()
