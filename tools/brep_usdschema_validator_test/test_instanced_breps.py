# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Breps inside instances: validated once per prototype, by usdschema_validate_file and brep_array_handler.py."""

import subprocess
import sys
import tempfile
from pathlib import Path

TEST_ROOT = Path(__file__).resolve().parent
if str(TEST_ROOT) not in sys.path:
    sys.path.insert(0, str(TEST_ROOT))
try:
    from .utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase
except ImportError:
    from utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase

from brep_usdschema_validator import validate  # noqa: E402
from pxr import Usd  # noqa: E402

HANDLER = TEST_ROOT.parent / "brep_usdschema_validator_cli" / "brep_array_handler.py"


class InstancedBrepTestCase(BrepUsdSchemaValidatorBaseTestCase):
    def instancing_stage(self, fixture_name):
        """A stage whose only Breps are the fixture's /World, referenced by two instances, Inst_B and Inst_A."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        source = (self.test_files_dir / fixture_name).as_posix()
        instances = "".join(
            f'    def Xform "{name}" (\n        instanceable = true\n        references = @{source}@</World>\n    )\n    {{\n    }}\n'
            for name in ("Inst_B", "Inst_A")
        )
        path = Path(tmp.name) / "instances.usda"
        path.write_text(f'#usda 1.0\ndef Xform "Root"\n{{\n{instances}}}\n')
        return path

    def test_brep_inside_instances_is_validated_once(self):
        path = self.instancing_stage("DefectiveCube.usda")
        stage = Usd.Stage.Open(str(path))
        self.assertEqual(validate.brep_array_prim_paths(stage), ["/Root/Inst_A/DefectiveCube"])

        result = validate.usdschema_validate_file(str(path), workers=2, brep_only=True)
        self.assertEqual(result.brep_array_count, 1)
        self.assertFalse(result.passed)
        expected = "faceuse:faceIndex contains invalid index 99 in block #0. Expected to be in range [0, 6). @ /Root/Inst_A/DefectiveCube"
        self.assertTrue(any(message.endswith(expected) for message in result.messages), result.messages)

    def test_handler_validates_a_brep_inside_an_instance(self):
        path = self.instancing_stage("DefectiveCube.usda")
        result = subprocess.run([sys.executable, str(HANDLER), str(path)], capture_output=True, text=True, timeout=300)
        self.assertIn("Validating BrepArray at prim path: /Root/Inst_A/DefectiveCube", result.stdout)
        self.assertIn("Requirement: BA.115", result.stdout)
        self.assertNotIn("No BrepArray prims found", result.stdout)
