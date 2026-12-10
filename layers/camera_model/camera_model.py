"""Use this robot's measured camera model for the face tracker's 16:9 frames.

The problem (daemon 1.15.1 and main, issue pollen-robotics/reachy_mini#1627)
---------------------------------------------------------------------------
The face tracker turns a face pixel into a direction with a camera matrix that
``intrinsics_for_size`` derives from the 3840x2592 calibration. For the
Wireless 1280x720 stream the crop factor is a placeholder (1.0) and the two
axes are scaled differently, so off-centre angles come out 20-35 % too large
left-right and more up-down: the head aims past a face that is away from the
picture's centre.

What this layer does
--------------------
It rebinds ``intrinsics_for_size`` in the face-tracking module only. When the
call is for the Wireless calibration, with crop factor 1.0 and a 16:9 frame
(the 1280x720 stream and the scaled copies the detector uses), it returns the
matrix measured on this robot (``camera_model.json``, fractions of the frame
size). Any other call goes to the stock function unchanged. Distortion
coefficients are not touched. In 1.15.1 the Lite and Wireless specs share the
same calibration, so the layer cannot tell them apart from the matrix: install
it only on the Wireless robot it was measured on.

``apply`` refuses daemon versions it was not checked against, and the stock
code it relies on is checked at start-up, so a future daemon that fixes the
camera model (or changes this code) is never patched on top.
"""

from __future__ import annotations

import functools
import importlib.metadata
import json
from pathlib import Path
from typing import Any

import numpy as np

VERSION = "2026-12-09.1"
COMPATIBLE_DAEMON_VERSIONS = ("1.15.1", "1.16.0")
MODEL_PATH = Path(__file__).with_name("camera_model.json")
# The Wireless calibration at 3840x2592 (camera_constants, 1.15.1).
WIRELESS_FX = 2001.8076426486707
ASPECT_16_9 = 16.0 / 9.0

_ORIGINAL: Any = None
_MODULE: Any = None
_MODEL: dict[str, float] | None = None


def load_model(path: Path = MODEL_PATH) -> dict[str, float]:
    data = json.loads(path.read_text())
    model = {k: float(data[k]) for k in ("fx_per_width", "fy_per_height", "cx_per_width", "cy_per_height")}
    # Sanity: square pixels within 2 %, centre inside the middle half of the frame.
    fx_px = model["fx_per_width"] * 16.0
    fy_px = model["fy_per_height"] * 9.0
    if abs(fx_px / fy_px - 1.0) > 0.02:
        raise ValueError(f"camera model pixels are not square: {fx_px:.3f} vs {fy_px:.3f}")
    if not (0.25 < model["cx_per_width"] < 0.75 and 0.25 < model["cy_per_height"] < 0.75):
        raise ValueError("camera model centre is outside the middle of the frame")
    return model


def applies_to(K: Any, crop_scale: float, size: tuple[int, int]) -> bool:
    width, height = size
    return (
        abs(float(np.asarray(K)[0, 0]) - WIRELESS_FX) < 1e-3
        and float(crop_scale) == 1.0
        and height > 0
        and abs(width / height - ASPECT_16_9) < 0.01
    )


def measured_matrix(model: dict[str, float], size: tuple[int, int]) -> np.ndarray:
    width, height = size
    return np.array(
        [
            [model["fx_per_width"] * width, 0.0, model["cx_per_width"] * width],
            [0.0, model["fy_per_height"] * height, model["cy_per_height"] * height],
            [0.0, 0.0, 1.0],
        ]
    )


def _check_daemon() -> None:
    version = importlib.metadata.version("reachy-mini")
    if version not in COMPATIBLE_DAEMON_VERSIONS:
        raise RuntimeError(f"camera-model: daemon {version} not checked; not applied")


def apply_to_module(module: Any, model: dict[str, float]) -> None:
    global _ORIGINAL, _MODULE, _MODEL
    if _MODULE is not None:
        return
    original = getattr(module, "intrinsics_for_size", None)
    if original is None or not callable(original):
        raise RuntimeError("camera-model: face tracker has no intrinsics_for_size; not applied")

    @functools.wraps(original)
    def intrinsics_for_size(K: Any, crop_scale: float, target_size: tuple[int, int]) -> Any:
        if applies_to(K, crop_scale, target_size):
            return measured_matrix(model, target_size)
        return original(K, crop_scale, target_size)

    intrinsics_for_size.__camera_model__ = VERSION  # type: ignore[attr-defined]
    module.intrinsics_for_size = intrinsics_for_size
    _ORIGINAL, _MODULE, _MODEL = original, module, model


def apply() -> None:
    """Install the measured camera model for the daemon's face tracker, once."""
    _check_daemon()
    import reachy_mini.vision.face_tracking as face_tracking

    apply_to_module(face_tracking, load_model())


def revert() -> None:
    global _ORIGINAL, _MODULE, _MODEL
    if _MODULE is None:
        return
    _MODULE.intrinsics_for_size = _ORIGINAL
    _ORIGINAL = _MODULE = _MODEL = None


def is_applied() -> bool:
    return _MODULE is not None
