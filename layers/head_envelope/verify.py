"""Startup verifier for the head-envelope hook."""

from __future__ import annotations

import json

import head_envelope as layer
from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
from reachy_mini.kinematics import analytical_kinematics  # type: ignore[import-untyped]


def main() -> None:
    if not layer.is_applied():
        raise SystemExit("head-envelope hook is not applied")
    ik = analytical_kinematics.AnalyticalKinematics.ik
    if getattr(ik, layer._MARKER, None) != layer.VERSION:
        raise SystemExit("head-envelope wrapper on AnalyticalKinematics.ik is missing or has the wrong version")
    paths = sorted(
        route.path for route in sdk_ws.router.routes
        if getattr(getattr(route, "endpoint", None), layer._MARKER, None) == layer.VERSION
    )
    if sorted(paths) != sorted([layer.ROUTE_PREFIX + "/status", layer.ROUTE_PREFIX + "/settings"]):
        raise SystemExit(f"head-envelope route missing: {paths}")
    status = layer.status()
    if not status["stops_checked_against_simulator_model"]:
        raise SystemExit("head-envelope stops were not checked against the simulator model")
    print(json.dumps({"applied": True, "version": layer.VERSION, "stops_deg": status["stops_deg"], "routes": paths}))


if __name__ == "__main__":
    main()
