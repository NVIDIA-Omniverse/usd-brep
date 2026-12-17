# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import shutil
import subprocess
import sys
import unittest
from pathlib import Path


@unittest.skipUnless(sys.platform.startswith("linux") and shutil.which("readelf"), "requires Linux readelf")
class TestPythonLinkage(unittest.TestCase):
    def test_libraries_do_not_link_libpython_directly(self):
        import _omni_solid

        artifacts = [Path(_omni_solid.__file__)]
        # Developer/test modules and first-party USD bridges vary by build configuration.
        for pattern in ("_smlib_*.so", "lib*USD*.so"):
            artifacts.extend(sorted(artifacts[0].parent.glob(pattern)))
        for artifact in artifacts:
            with self.subTest(library=artifact.name):
                result = subprocess.run(
                    ["readelf", "--dynamic", str(artifact)], check=True, capture_output=True, text=True
                )
                needed = [line for line in result.stdout.splitlines() if "(NEEDED)" in line]
                self.assertTrue(needed, "expected ELF shared-library dependencies")
                self.assertFalse(any("libpython" in line for line in needed), "\n".join(needed))
