"""Startup verifier for the face-tracking-tuning hook."""

from __future__ import annotations

import json
import math

import face_tracking_tuning as layer
from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
from reachy_mini.daemon.backend.robot.backend import (  # type: ignore[import-untyped]
    RobotBackend,
)


def main() -> None:
    if not layer.is_applied():
        raise SystemExit("face-tracking-tuning hook is not applied")
    if getattr(RobotBackend.step_head_tracking, layer._MARKER, None) != layer.VERSION:
        raise SystemExit("face-tracking-tuning wrapper on step_head_tracking is missing or has the wrong version")
    trim = math.degrees(abstract._TRACKING_PITCH_TRIM_RAD)
    if abs(trim - layer.DEFAULT_PITCH_TRIM_DEG) > 1e-6:
        raise SystemExit(f"pitch trim is {trim} deg, expected {layer.DEFAULT_PITCH_TRIM_DEG}")
    paths = sorted(
        route.path for route in sdk_ws.router.routes
        if getattr(getattr(route, "endpoint", None), layer._MARKER, None) == layer.VERSION
    )
    expected = sorted(layer.ROUTE_PREFIX + suffix for suffix in ("/status", "/settings"))
    if paths != expected:
        raise SystemExit(f"face-tracking-tuning routes missing: {paths}")
    print(json.dumps({"applied": True, "version": layer.VERSION, "pitch_trim_deg": trim, "routes": paths}))


if __name__ == "__main__":
    main()
