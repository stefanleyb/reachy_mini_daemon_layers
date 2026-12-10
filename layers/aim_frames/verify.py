"""Startup verifier for the aim-frames hook."""

from __future__ import annotations

import json

import aim_frames as layer
from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
from reachy_mini.daemon.backend.robot.backend import (  # type: ignore[import-untyped]
    RobotBackend,
)


def main() -> None:
    if not layer.is_applied():
        raise SystemExit("aim-frames hook is not applied")
    for name in ("step_head_tracking", "update_target_head_joints_from_ik", "_quiesce_aim_sources", "wake_up"):
        if getattr(getattr(RobotBackend, name), layer._MARKER, None) != layer.VERSION:
            raise SystemExit(f"aim-frames wrapper on {name} is missing or has the wrong version")
    if getattr(abstract.GotoMove, layer._MARKER, None) != layer.VERSION:
        raise SystemExit("aim-frames GotoMove is not installed")
    from reachy_mini.daemon import commands, ws_server  # type: ignore[import-untyped]

    for owner, name in (
        (ws_server, "message_adapter"),
        (commands, "command_adapter"),
        (commands.CommandServer, "process_command"),
        (ws_server.WSServer, "_handle_task_request"),
    ):
        if getattr(getattr(owner, name), layer._MARKER, None) != layer.VERSION:
            raise SystemExit(f"aim-frames command-field reader on {name} is missing or has the wrong version")
    paths = sorted(
        route.path for route in sdk_ws.router.routes
        if getattr(getattr(route, "endpoint", None), layer._MARKER, None) == layer.VERSION
    )
    expected = sorted(layer.ROUTE_PREFIX + suffix for suffix in ("/status", "/settings", "/control"))
    if paths != expected:
        raise SystemExit(f"aim-frames routes missing: {paths}")
    print(json.dumps({"applied": True, "version": layer.VERSION, "daemon_adapter": layer._ADAPTER.get("name"), "routes": paths}))


if __name__ == "__main__":
    main()
