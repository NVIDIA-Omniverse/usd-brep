# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import ctypes
import gc
from pathlib import Path
import sys
import unittest
import weakref

import usd_brep as sm


class TestPolyBrepLifetime(unittest.TestCase):
    def mesh(self, origin=(0, 0, 0)):
        return sm.tessellate(sm.create_box(origin, 2, 2, 2))

    def test_topology_views_keep_mesh_alive_without_parent_cycles(self):
        for accessor in (lambda mesh: mesh.get_faces()[0],
                         lambda mesh: mesh.get_edges()[0],
                         lambda mesh: mesh.get_vertices()[0],
                         lambda mesh: mesh.get_edges()[0].get_start_vertex(),
                         lambda mesh: mesh.ray_intersection((-1, 1, 1), (1, 0, 0), 1e-6, 1e-5)[0]["face"]):
            with self.subTest(accessor=accessor):
                mesh = self.mesh()
                owner = weakref.ref(mesh)
                view = accessor(mesh)
                del mesh
                gc.collect()
                self.assertIsNotNone(owner())
                self.assertIs(view.get_poly_brep(), owner())
                del view
                gc.collect()
                self.assertIsNone(owner())

    def test_mesh_arrays_are_independent_of_mesh_lifetime(self):
        mesh = self.mesh()
        owner = weakref.ref(mesh)
        arrays = mesh.to_mesh_arrays()
        del mesh
        gc.collect()
        self.assertIsNone(owner())
        self.assertGreater(len(arrays["points"]), 0)
        self.assertGreater(len(arrays["faces"]), 0)

    def test_consumed_meshes_do_not_get_deleted_twice(self):
        a, b = self.mesh(), self.mesh((1, 0, 0))
        result = sm.poly_boolean_union(a, b)
        del a, b
        gc.collect()
        self.assertAlmostEqual(result.mass_properties()["volume"], 12)
        del result
        gc.collect()

    def test_rejected_boolean_does_not_discard_mesh(self):
        mesh = self.mesh()
        with self.assertRaises(RuntimeError):
            sm.poly_boolean_union(mesh, mesh)
        self.assertAlmostEqual(mesh.mass_properties()["volume"], 8)

    @unittest.skipUnless(sys.platform.startswith("linux"), "uses Linux RSS and glibc malloc_trim")
    def test_repeated_tessellation_releases_mesh_storage(self):
        libc = ctypes.CDLL(None)
        if not hasattr(libc, "malloc_trim"):
            self.skipTest("glibc malloc_trim is unavailable")
        libc.malloc_trim.argtypes = [ctypes.c_size_t]

        def rss():
            gc.collect()
            libc.malloc_trim(0)
            return next(int(line.split()[1]) * 1024 for line in
                        Path("/proc/self/status").read_text().splitlines() if line.startswith("VmRSS:"))

        body = sm.create_cylinder((0, 0, 0), 4, 12)
        for _ in range(3):
            sm.tessellate(body, curve_angle_tolerance_deg=15,
                          surface_angle_tolerance_deg=15, max_edge_length=0.35)
        before = rss()
        for _ in range(8):
            sm.tessellate(body, curve_angle_tolerance_deg=15,
                          surface_angle_tolerance_deg=15, max_edge_length=0.35)
        # Allows allocator/caching noise; the unfixed loop retains about 146 MiB.
        self.assertLess(rss() - before, 32 * 1024 * 1024)
