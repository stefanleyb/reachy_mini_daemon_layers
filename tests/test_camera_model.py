"""camera-model hook, exercised against the REAL 1.15.1 face-tracking module.

Run with PYTHONPATH pointing at a daemon 1.15.1 source tree (see the README);
on any other version the suite skips. GStreamer is never started.
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "camera_model"


def load():
    spec = importlib.util.spec_from_file_location("camera_model", LAYER / "camera_model.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules["camera_model"] = module
    spec.loader.exec_module(module)
    return module


class CameraModelTest(unittest.TestCase):
    def setUp(self) -> None:
        self.layer = load()
        import reachy_mini.vision.face_tracking as ft
        from reachy_mini.media.camera_constants import ReachyMiniWirelessCamSpecs

        self.ft, self.specs = ft, ReachyMiniWirelessCamSpecs()
        self.stock = ft.intrinsics_for_size
        with mock.patch.object(importlib.metadata, "version", return_value="1.15.1"):
            self.layer.apply()

    def tearDown(self) -> None:
        self.layer.revert()

    def test_the_tracker_gets_the_measured_matrix_for_its_frames(self) -> None:
        crop = self.specs.default_resolution.value[3]
        K = self.ft.intrinsics_for_size(self.specs.K, crop, (320, 180))
        np.testing.assert_allclose(K, [[224.6, 0, 142.1], [0, 226.3, 103.2], [0, 0, 1]], atol=1e-6)
        K720 = self.ft.intrinsics_for_size(self.specs.K, crop, (1280, 720))
        np.testing.assert_allclose(K720[0, 0], 898.4, atol=1e-6)

    def test_other_cameras_and_modes_are_untouched(self) -> None:
        other_K = self.specs.K.copy()
        other_K[0, 0] += 10.0  # another calibration
        for K, crop, size in ((other_K, 1.0, (320, 180)), (self.specs.K, 1.115, (320, 180)), (self.specs.K, 1.0, (320, 240))):
            np.testing.assert_array_equal(self.ft.intrinsics_for_size(K, crop, size), self.stock(K, crop, size))

    def test_revert_restores_the_stock_function(self) -> None:
        self.layer.revert()
        self.assertIs(self.ft.intrinsics_for_size, self.stock)

    def test_refuses_an_unchecked_daemon(self) -> None:
        self.layer.revert()
        with mock.patch.object(importlib.metadata, "version", return_value="1.16.0"):
            with self.assertRaises(RuntimeError):
                self.layer.apply()
        self.assertFalse(self.layer.is_applied())

    def test_rejects_a_model_with_non_square_pixels(self) -> None:
        bad = LAYER.parent / "_bad_model.json"
        bad.write_text('{"fx_per_width": 0.52, "fy_per_height": 0.77, "cx_per_width": 0.5, "cy_per_height": 0.5}')
        try:
            with self.assertRaises(ValueError):
                self.layer.load_model(bad)
        finally:
            bad.unlink()

    def test_the_sitting_still_check_agrees(self) -> None:
        """A face near the picture's side comes out several degrees further out with the stock model."""
        from reachy_mini.media.camera_utils import undistort_points

        crop = self.specs.default_resolution.value[3]
        measured = self.ft.intrinsics_for_size(self.specs.K, crop, (320, 180))
        stock = self.stock(self.specs.K, crop, (320, 180))
        D = self.specs.D
        u = 290.0
        a_meas = np.degrees(np.arctan(undistort_points(u, 103.2, measured, D)[0]))
        a_stock = np.degrees(np.arctan(undistort_points(u, 103.2, stock, D)[0]))
        self.assertGreater(a_stock - a_meas, 4.0)


if __name__ == "__main__":
    unittest.main()
