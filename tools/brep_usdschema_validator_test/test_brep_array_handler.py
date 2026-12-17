# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""brep_array_handler.py, which validate_directory.sh runs: its output and its exit status."""

import subprocess
import sys
from pathlib import Path

TEST_ROOT = Path(__file__).resolve().parent
if str(TEST_ROOT) not in sys.path:
    sys.path.insert(0, str(TEST_ROOT))
try:
    from .utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase
except ImportError:
    from utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase

# brep_usdschema_validator_cli sits next to brep_usdschema_validator_test in the source tree and in the release package.
HANDLER = TEST_ROOT.parent / "brep_usdschema_validator_cli" / "brep_array_handler.py"


class BrepArrayHandlerTestCase(BrepUsdSchemaValidatorBaseTestCase):
    def run_handler(self, fixture_name, expected_returncode):
        result = subprocess.run(
            [sys.executable, str(HANDLER), str(self.test_files_dir / fixture_name)],
            capture_output=True,
            text=True,
            timeout=300,
        )
        self.assertEqual(result.returncode, expected_returncode, result.stdout + result.stderr)
        # The handler prints a traceback and carries on when validation raises.
        self.assertNotIn("Traceback", result.stdout + result.stderr)
        return result.stdout

    def test_valid_fixture_passes(self):
        self.assertIn("Validation passed: No issues found.", self.run_handler("CubeBrepArray.usda", 0))

    def test_invalid_fixture_reports_its_requirement(self):
        output = self.run_handler("Test_BA_115_Invalid_faceuse_faceIndex__out_of_range.usda", 1)
        self.assertIn("Requirement: BA.115", output)
        self.assertNotIn("Validation passed", output)

    def test_missing_file_cannot_be_validated(self):
        self.assertIn("USD file not found", self.run_handler("no_such_file.usda", 2))

    def test_prim_that_cannot_be_checked_exits_2(self):
        # CheckPrim raising must not pass the file: run the handler with a CheckPrim that raises.
        script = (
            "import runpy, sys\n"
            f"sys.path.insert(0, {str(HANDLER.parents[1])!r})\n"
            "from brep_usdschema_validator import BrepUsdSchemaValidator\n"
            "def fail(self, prim):\n"
            "    raise ValueError('cannot check')\n"
            "BrepUsdSchemaValidator.CheckPrim = fail\n"
            f"sys.argv = [{str(HANDLER)!r}, {str(self.test_files_dir / 'CubeBrepArray.usda')!r}]\n"
            f"runpy.run_path({str(HANDLER)!r}, run_name='__main__')\n"
        )
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=300)
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("could not be validated", result.stdout)
        self.assertNotIn("Validation passed", result.stdout)
