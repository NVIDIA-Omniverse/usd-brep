# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Write the PrelimBrep stages the hdUsdBrep tests render.

Usage: make_fixtures.py <box.usda> <two-bodies.usda>
"""

import os
import sys

if sys.platform == "win32":
    # Python ignores PATH when resolving an extension module's DLLs.
    _dll_directories = [
        os.add_dll_directory(os.path.abspath(path))
        for path in os.environ["PATH"].split(os.pathsep)
        if os.path.isdir(path)
    ]

import _omni_solid as sm

box_path, two_bodies_path = sys.argv[1:]
box = sm.create_box((0, 0, 0), 10, 10, 10)
sm.usd.export_brep(box, box_path)
sm.usd.export_breps([box, sm.create_box((20, 0, 0), 5, 5, 5)], two_bodies_path)
