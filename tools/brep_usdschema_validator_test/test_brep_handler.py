# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""brep_handler.py, which validate_directory.sh runs: its output and its exit status."""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TEST_ROOT = Path(__file__).resolve().parent
if str(TEST_ROOT) not in sys.path:
    sys.path.insert(0, str(TEST_ROOT))
try:
    from .utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase
except ImportError:
    from utils.base_test_case import BrepUsdSchemaValidatorBaseTestCase

# brep_usdschema_validator_cli sits next to brep_usdschema_validator_test in the source tree and in the release package.
HANDLER = TEST_ROOT.parent / "brep_usdschema_validator_cli" / "brep_handler.py"
VALIDATE_DIRECTORY = TEST_ROOT.parent / "brep_usdschema_validator_cli" / "validate_directory.sh"


class BrepHandlerTestCase(BrepUsdSchemaValidatorBaseTestCase):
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
        self.assertIn("Validation passed: No issues found.", self.run_handler("CubeBrep.usda", 0))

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
            f"sys.argv = [{str(HANDLER)!r}, {str(self.test_files_dir / 'CubeBrep.usda')!r}]\n"
            f"runpy.run_path({str(HANDLER)!r}, run_name='__main__')\n"
        )
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=300)
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("could not be validated", result.stdout)
        self.assertNotIn("Validation passed", result.stdout)

    def test_brep_array_prim_fails(self):
        # The cube as an earlier version typed it; run_handler takes the absolute path as is.
        with tempfile.TemporaryDirectory() as tmp:
            legacy = Path(tmp) / "CubeBrep.usda"
            legacy.write_text((self.test_files_dir / "CubeBrep.usda").read_text().replace('def PrelimBrep "', 'def BrepArray "'))
            output = self.run_handler(legacy, 1)
        self.assertIn("BrepArray prims are no longer read", output)

    def _run_validate_directory(self, directory, expected_returncode):
        env = os.environ.copy()
        env["PYTHON"] = sys.executable
        result = subprocess.run(
            ["bash", str(VALIDATE_DIRECTORY), str(directory)],
            capture_output=True,
            text=True,
            env=env,
            timeout=300,
        )
        self.assertEqual(result.returncode, expected_returncode, result.stdout + result.stderr)
        return result.stdout

    @unittest.skipIf(sys.platform == "win32", "validate_directory.sh is a POSIX shell script")
    def test_validate_directory_counts_unchecked_file_separately(self):
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copy(self.test_files_dir / "CubeBrep.usda", Path(tmp) / "valid.usda")
            (Path(tmp) / "malformed.usda").write_text("#usda 1.0\ndef PrelimBrep \"Broken\" {\n")
            output = self._run_validate_directory(tmp, 2)
        self.assertIn("Total files processed: 2", output)
        self.assertIn("Files passed: 1", output)
        self.assertIn("Files failed: 0", output)
        self.assertIn("Files unchecked: 1", output)
        self.assertNotIn("SUCCESS:", output)

    @unittest.skipIf(sys.platform == "win32", "validate_directory.sh is a POSIX shell script")
    def test_validate_directory_distinguishes_failed_from_unchecked(self):
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copy(self.test_files_dir / "CubeBrep.usda", Path(tmp) / "valid.usda")
            shutil.copy(
                self.test_files_dir / "Test_BA_115_Invalid_faceuse_faceIndex__out_of_range.usda",
                Path(tmp) / "invalid.usda",
            )
            output = self._run_validate_directory(tmp, 1)
        self.assertIn("Total files processed: 2", output)
        self.assertIn("Files passed: 1", output)
        self.assertIn("Files failed: 1", output)
        self.assertIn("Files unchecked: 0", output)
        self.assertNotIn("SUCCESS:", output)

    @unittest.skipIf(sys.platform == "win32", "validate_directory.sh is a POSIX shell script")
    def test_validate_directory_all_valid_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copy(self.test_files_dir / "CubeBrep.usda", Path(tmp) / "valid.usda")
            output = self._run_validate_directory(tmp, 0)
        self.assertIn("Total files processed: 1", output)
        self.assertIn("Files passed: 1", output)
        self.assertIn("Files failed: 0", output)
        self.assertIn("Files unchecked: 0", output)
        self.assertIn("SUCCESS:", output)
