"""Startup verifier for the body-catch-up hook."""

from __future__ import annotations

import json

import body_catch_up as layer
from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
from reachy_mini.daemon.backend.robot.backend import (  # type: ignore[import-untyped]
    RobotBackend,
)


def main() -> None:
    if not layer.is_applied():
        raise SystemExit("body-catch-up hook is not applied")
    for name in ("step_head_tracking", "update_target_head_joints_from_ik"):
        if getattr(getattr(RobotBackend, name), layer._MARKER, None) != layer.VERSION:
            raise SystemExit(f"body-catch-up wrapper on {name} is missing or has the wrong version")
    if getattr(abstract.GotoMove, layer._MARKER, None) != layer.VERSION:
        raise SystemExit("body-catch-up GotoMove is not installed")
    paths = sorted(
        route.path for route in sdk_ws.router.routes
        if getattr(getattr(route, "endpoint", None), layer._MARKER, None) == layer.VERSION
    )
    expected = sorted(layer.ROUTE_PREFIX + suffix for suffix in ("/status", "/settings"))
    if paths != expected:
        raise SystemExit(f"body-catch-up routes missing: {paths}")
    print(json.dumps({"applied": True, "version": layer.VERSION, "daemon_adapter": layer._ADAPTER.get("name"), "routes": paths}))


if __name__ == "__main__":
    main()
