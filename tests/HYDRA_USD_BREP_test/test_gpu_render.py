# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render a PrelimBrep stage with Storm on a hardware OpenGL context in each hdUsdBrep display mode.

Usage: test_gpu_render.py <stage.usda> <output directory>

Writes one PNG per render to the output directory.
"""

import ctypes
import sys
import unittest
from pathlib import Path

import numpy
from pxr import Plug, Tf, Usd, UsdAppUtils, UsdGeom
from PySide6.QtCore import QSize
from PySide6.QtGui import QGuiApplication, QImage, QOffscreenSurface, QOpenGLContext
from PySide6.QtOpenGL import QOpenGLFramebufferObject

SHADED, WIREFRAME, BOUNDARIES = 0, 1, 2

GL_VENDOR, GL_RENDERER = 0x1F00, 0x1F01
SOFTWARE_RENDERERS = ("llvmpipe", "softpipe", "swrast", "software", "swiftshader")

IMAGE_WIDTH = 640
# A pixel shows geometry when a channel exceeds this over the black background.
BACKGROUND_LEVEL = 32
# A pixel differs between two renders when a channel differs by more than this.
CHANGE_TOLERANCE = 16
# Fractions of the image (shaded) or of the shaded geometry's pixels (the rest).
# TODO: First-guess thresholds; the L40 CI runners measure 23%, 6.7%, 3.0% and 101.3%.
MIN_SHADED_COVERAGE = 0.01
WIREFRAME_COVERAGE = (0.01, 0.25)
MIN_BOUNDARY_CHANGE = 0.01
MIN_BOUNDARY_COVERAGE = 0.99


class HdUsdBrepDisplay:
    """The hdUsdBrep plugin's C API for switching display modes."""

    def __init__(self):
        plugin = Plug.Registry().GetPluginWithName("hdUsdBrep")
        if not plugin:
            raise RuntimeError("hdUsdBrep is not registered")
        plugin.Load()
        library = ctypes.CDLL(plugin.path)
        self._set = library.HdUsdBrepSetDisplayMode
        self._set.argtypes, self._set.restype = [ctypes.c_int], None
        self._apply = library.HdUsdBrepApplyPendingDisplayMode
        self._apply.argtypes, self._apply.restype = [], None

    def set_mode(self, mode):
        # Must run on the thread that created the scene index, which is FrameRecorder's.
        self._set(mode)
        self._apply()


def load_rgb(path):
    image = QImage(str(path))
    if image.isNull():
        raise AssertionError(f"could not read {path}")
    image = image.convertToFormat(QImage.Format.Format_RGB888)
    rows = numpy.frombuffer(image.constBits(), numpy.uint8).reshape(image.height(), image.bytesPerLine())
    return rows[:, : image.width() * 3].reshape(image.height(), image.width(), 3).copy()


def coverage(rgb):
    return int(numpy.count_nonzero(rgb.max(axis=2) > BACKGROUND_LEVEL))


def changed(a, b):
    return int(numpy.count_nonzero(numpy.abs(a.astype(numpy.int16) - b).max(axis=2) > CHANGE_TOLERANCE))


class GpuRenderTest(unittest.TestCase):
    stage_path: Path
    output: Path

    @classmethod
    def setUpClass(cls):
        cls.output.mkdir(parents=True, exist_ok=True)
        # FrameRecorder needs a current context with a bound FBO, as in OpenUSD's usdrecord.
        cls.app = QGuiApplication(sys.argv[:1])
        cls.surface = QOffscreenSurface()
        cls.surface.create()
        cls.addClassCleanup(cls.surface.destroy)
        cls.context = QOpenGLContext()
        if not cls.context.create() or not cls.context.makeCurrent(cls.surface):
            raise RuntimeError("could not make an OpenGL context current")
        cls.addClassCleanup(cls.context.doneCurrent)
        cls.fbo = QOpenGLFramebufferObject(QSize(1, 1))
        cls.fbo.bind()
        cls.addClassCleanup(cls._release, "fbo")

        functions = cls.context.functions()
        renderer = functions.glGetString(GL_RENDERER)
        print(f"GPU: {functions.glGetString(GL_VENDOR)}; {renderer}", file=sys.stderr)
        if any(name in renderer.lower() for name in SOFTWARE_RENDERERS):
            raise RuntimeError(f"software OpenGL renderer: {renderer}")

        cls.display = HdUsdBrepDisplay()
        cls.stage = Usd.Stage.Open(str(cls.stage_path))
        # Storm frees its GL resources with the recorder, so it must go before the FBO and context.
        cls.recorder = UsdAppUtils.FrameRecorder("HdStormRendererPlugin", True)
        cls.addClassCleanup(cls._release, "recorder")
        if cls.recorder.GetCurrentRendererId() != "HdStormRendererPlugin":
            raise RuntimeError("Storm is not available")
        cls.recorder.SetImageWidth(IMAGE_WIDTH)
        cls.shaded = cls.render(SHADED, "shaded")

    @classmethod
    def _release(cls, name):
        # Wrapped USD calls raise Tf errors as exceptions; destructors only post them.
        mark = Tf.Error.Mark()
        delattr(cls, name)
        mark.RaiseIfNotClean()

    @classmethod
    def render(cls, mode, name):
        cls.display.set_mode(mode)
        path = cls.output / f"{name}.png"
        # An invalid camera frames the stage bounds.
        if not cls.recorder.Record(cls.stage, UsdGeom.Camera(), Usd.TimeCode.Default(), str(path)):
            raise AssertionError(f"failed to record {path}")
        return load_rgb(path)

    def test_shaded_draws_geometry(self):
        pixels = self.shaded.shape[0] * self.shaded.shape[1]
        print(f"shaded coverage: {coverage(self.shaded)} of {pixels}", file=sys.stderr)
        self.assertGreater(coverage(self.shaded), pixels * MIN_SHADED_COVERAGE)

    def test_wireframe_draws_lines_without_surfaces(self):
        wireframe = coverage(self.render(WIREFRAME, "wireframe")) / coverage(self.shaded)
        print(f"wireframe coverage: {wireframe:.1%} of shaded", file=sys.stderr)
        self.assertGreater(wireframe, WIREFRAME_COVERAGE[0], "no wireframe lines")
        self.assertLess(wireframe, WIREFRAME_COVERAGE[1], "surfaces drawn in wireframe mode")

    def test_boundaries_draw_curves_over_surfaces(self):
        boundaries = self.render(BOUNDARIES, "boundaries")
        change = changed(boundaries, self.shaded) / coverage(self.shaded)
        kept = coverage(boundaries) / coverage(self.shaded)
        print(f"boundaries: {change:.1%} changed, {kept:.1%} coverage of shaded", file=sys.stderr)
        self.assertGreater(change, MIN_BOUNDARY_CHANGE, "no boundary curves over the surfaces")
        self.assertGreaterEqual(kept, MIN_BOUNDARY_COVERAGE, "surfaces lost")

    def test_shaded_after_other_modes_matches(self):
        self.render(WIREFRAME, "before-restore-wireframe")
        self.render(BOUNDARIES, "before-restore-boundaries")
        numpy.testing.assert_array_equal(self.render(SHADED, "restored"), self.shaded)


if __name__ == "__main__":
    GpuRenderTest.stage_path, GpuRenderTest.output = Path(sys.argv[1]), Path(sys.argv[2])
    unittest.main(argv=sys.argv[:1], verbosity=2)
