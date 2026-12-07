"""Start-up verifier for the camera-model hook: proves the measured model is in force."""

from __future__ import annotations

import json

import numpy as np

import camera_model as layer


def main() -> None:
    if not layer.is_applied():
        raise SystemExit("camera-model hook is not applied")
    import reachy_mini.vision.face_tracking as face_tracking
    from reachy_mini.media.camera_constants import ReachyMiniWirelessCamSpecs

    fn = face_tracking.intrinsics_for_size
    if getattr(fn, "__camera_model__", None) != layer.VERSION:
        raise SystemExit("face tracker does not use the camera-model wrapper")
    specs = ReachyMiniWirelessCamSpecs()
    crop = specs.default_resolution.value[3]
    K = fn(specs.K, crop, (320, 180))
    expected = layer.measured_matrix(layer.load_model(), (320, 180))
    if not np.allclose(K, expected):
        raise SystemExit("face tracker's 320x180 camera matrix is not the measured one")
    print(json.dumps({"applied": True, "version": layer.VERSION, "K_320x180": np.round(K, 2).tolist()}))


if __name__ == "__main__":
    main()
