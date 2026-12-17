# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tools/scripts"))
from usdview_hdusdbrep import release_paths, usdview_environment

parser = argparse.ArgumentParser()
parser.add_argument("--gpu-images", type=Path, help="also run the GPU Storm render test, writing its PNGs here")
args = parser.parse_args()

build, _, _, schema = release_paths()
env, interpreter, _ = usdview_environment()
env["OMNISOLID_PLUGIN_PATH"] = str(schema)

with tempfile.TemporaryDirectory(prefix="hdUsdBrep-tests-") as temp:
    box = Path(temp) / "box.usda"
    two_bodies = Path(temp) / "two-bodies.usda"
    subprocess.run([interpreter, HERE / "make_fixtures.py", box, two_bodies], env=env, check=True)
    test_app = build / ("HYDRA_USD_BREP_test_app.exe" if sys.platform == "win32" else "HYDRA_USD_BREP_test_app")
    subprocess.run([test_app, schema, box, build / "plugins/hdUsdBrep", two_bodies], env=env, check=True)
    if args.gpu_images:
        subprocess.run(
            [interpreter, HERE / "test_gpu_render.py", two_bodies, args.gpu_images.resolve()],
            env=env,
            check=True,
            timeout=120,
        )
