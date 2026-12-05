"""Conversation app tool: choose how Reachy faces the user.

An external tool for Pollen's Conversation app (loaded from
``REACHY_MINI_EXTERNAL_TOOLS_DIRECTORY``), working with the daemon layer
``turn-towards-person``. It lets the voice model choose between:

* ``turn_towards``: the robot turns its head and body towards the user's
  direction, while its expressions keep playing (the layer's head mode);
* ``track_face``: the head follows the user's face closely (Pollen's tracking);
* ``stop``: stop paying attention to the user.

It replaces the built-in ``head_tracking`` tool in a profile: tracking itself
is still switched through the app's own movement manager, so the app's pause
while it speaks and its clean shutdown keep working unchanged; the tool only
adds the choice of head mode, through the layer's local routes.

The two requests may reach the daemon in either order: the layer keeps the
last mode asked for, and the app's tracking start never overrides it once
tracking is already on.
"""

from __future__ import annotations

import logging
from typing import Any

import httpx

from reachy_mini_conversation_app.tools.core_tools import Tool, ToolDependencies

logger = logging.getLogger(__name__)

ROUTE_PREFIX = "/api/layers/turn-towards-person"
TIMEOUT_S = 2.0
MODES = ("turn_towards", "track_face", "stop")


def daemon_base_url(deps: ToolDependencies) -> str:
    """The daemon the app is connected to (the robot itself, normally)."""
    client = getattr(getattr(deps, "reachy_mini", None), "client", None)
    host = getattr(client, "host", None) or "127.0.0.1"
    port = getattr(client, "port", None) or 8000
    if ":" in str(host) and not str(host).startswith("["):
        host = f"[{host}]"  # IPv6 literal
    return f"http://{host}:{port}"


class TurnTowardsPerson(Tool):
    """Choose how the robot faces the user: turn towards, track the face, or stop."""

    name = "turn_towards_person"
    description = (
        "Choose how you face the user. "
        "'turn_towards': turn your head and body towards the user and keep facing them "
        "while your expressions keep playing; use it when asked to face, turn to, look at, "
        "or pay attention to the user. "
        "'track_face': follow the user's face closely with the head; use it only when "
        "asked to follow or track their face. "
        "'stop': stop following the user."
    )
    needs_response = False
    parameters_schema = {
        "type": "object",
        "properties": {
            "mode": {
                "type": "string",
                "enum": list(MODES),
                "description": "turn_towards, track_face, or stop.",
            },
        },
        "required": ["mode"],
    }

    async def __call__(self, deps: ToolDependencies, **kwargs: Any) -> dict[str, Any]:
        """Switch tracking through the app, then the head mode through the layer."""
        mode = kwargs.get("mode")
        if mode not in MODES:
            return {"error": f"mode must be one of {', '.join(MODES)}"}
        logger.info("Tool call: turn_towards_person mode=%s", mode)

        if mode == "stop":
            deps.movement_manager.set_head_tracking(False)
            return {"status": "stopped following"}

        deps.movement_manager.set_head_tracking(True)
        path = "/enable" if mode == "turn_towards" else "/disable"
        url = daemon_base_url(deps) + ROUTE_PREFIX + path
        try:
            async with httpx.AsyncClient(timeout=TIMEOUT_S) as client:
                response = await client.post(url)
            response.raise_for_status()
        except Exception as exc:  # noqa: BLE001 - the conversation must go on
            logger.warning("turn_towards_person: %s failed: %s", url, exc)
            if mode == "track_face":
                # Without the layer, stock tracking is exactly "track the face".
                return {"status": "following your face"}
            return {
                "error": "turning towards the user is not available on this robot; "
                "following their face instead"
            }
        return {"status": "turning towards you" if mode == "turn_towards" else "following your face"}
