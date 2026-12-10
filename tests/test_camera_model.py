"""camera-model hook, exercised against the REAL face-tracking module.

Run directly: ``python tests/test_camera_model.py`` runs once per daemon
version in ``DAEMON_REFS`` (real source exported from ``upstream/reachy_mini``).
GStreamer is never started.
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
import os
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "camera_model"

UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
# Each daemon version is exported from upstream/reachy_mini and tested in its
# own process, reporting that version as the installed one (see main()).
DAEMON_REFS = {"1.15.1": "v1.15.1", "1.16.0": "v1.16.0"}


def _export(ref: str) -> Path:
    import subprocess

    target = ROOT / "tests" / ".daemon_src" / ref
    if not (target / "src" / "reachy_mini").is_dir():
        target.mkdir(parents=True, exist_ok=True)
        archive = subprocess.run(
            ["git", "-C", str(UPSTREAM_REPO), "archive", ref, "src/reachy_mini"],
            check=True, capture_output=True,
        ).stdout
        subprocess.run(["tar", "-x", "-C", str(target)], input=archive, check=True)
    return target / "src"


def _report_exported_daemon() -> None:
    """Make the exported tree look installed: its version, its location."""
    src = Path(os.environ["REACHY_MINI_UPSTREAM_SRC"])
    sys.path.insert(0, str(src))
    real_version, real_distribution = importlib.metadata.version, importlib.metadata.distribution

    class _Exported:
        def __init__(self, dist):
            self._dist = dist

        def __getattr__(self, name):
            return getattr(self._dist, name)

        def locate_file(self, path):
            return src / path

    def version(name):
        return os.environ["REACHY_MINI_DAEMON_VERSION"] if name == "reachy-mini" else real_version(name)

    def distribution(name):
        dist = real_distribution(name)
        return _Exported(dist) if name == "reachy-mini" else dist

    importlib.metadata.version, importlib.metadata.distribution = version, distribution


def _version_loop() -> int:
    import subprocess

    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== {Path(__file__).name} on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)),
                   REACHY_MINI_DAEMON_VERSION=name)
        status |= subprocess.run([sys.executable, __file__], env=env).returncode
    return status


if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
    _report_exported_daemon()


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
        with mock.patch.object(importlib.metadata, "version", return_value="9.9.9"):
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
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        unittest.main()
    sys.exit(_version_loop())
