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

The layer is asked first. Its ``/enable`` refuses unless the robot is awake
(motors on, no move running, head out of the folded position), and then the
tool does not start tracking either. The tool only reports what it knows:

* the layer accepted: tracking is started through the app;
* the layer is known to be absent (no such route, or not running): stock
  tracking, which is what "track my face" means, is started instead;
* anything else (timeout, server error): the live head mode is read back
  from ``/status``; if it cannot be confirmed, the tool reports a failure and
  starts nothing.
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
        """Select the head mode through the layer, then switch tracking through the app."""
        mode = kwargs.get("mode")
        if mode not in MODES:
            return {"error": f"mode must be one of {', '.join(MODES)}"}
        logger.info("Tool call: turn_towards_person mode=%s", mode)

        if mode == "stop":
            deps.movement_manager.set_head_tracking(False)
            return {"status": "stopped following"}

        base = daemon_base_url(deps) + ROUTE_PREFIX
        wanted = TURN_MODE if mode == "turn_towards" else TRACK_MODE
        outcome = await _ask_layer(base, "/enable" if mode == "turn_towards" else "/disable", wanted)

        if outcome == "accepted":
            deps.movement_manager.set_head_tracking(True)
            return {"status": "turning towards you" if mode == "turn_towards" else "following your face"}
        if outcome == "absent":
            # Without the layer, stock tracking is exactly "track the face".
            deps.movement_manager.set_head_tracking(True)
            if mode == "track_face":
                return {"status": "following your face"}
            return {
                "error": "turning towards the user is not available on this robot; "
                "following their face instead"
            }
        if outcome.startswith("refused: "):
            return {"error": "cannot face the user now: " + outcome[len("refused: "):]}
        return {"error": "could not change how I face the user (the robot did not confirm it)"}


TURN_MODE = "turn towards the person"
TRACK_MODE = "track my face"


async def _ask_layer(base: str, path: str, wanted_mode: str) -> str:
    """Return "accepted", "absent", "refused: <reason>" or "unknown"."""
    try:
        async with httpx.AsyncClient(timeout=TIMEOUT_S) as client:
            response = await client.post(base + path)
            if response.status_code == 200:
                return "accepted"
            if response.status_code == 404 or (
                response.status_code == 503 and "not running" in _detail(response)
            ):
                return "absent"
            if response.status_code in (409, 422):
                return "refused: " + (_detail(response) or "the robot refused")
            logger.warning("turn_towards_person: %s answered %s", base + path, response.status_code)
    except Exception as exc:  # noqa: BLE001 - the conversation must go on
        logger.warning("turn_towards_person: %s failed: %s", base + path, exc)
    # Ambiguous: did the mode change or not? Ask the daemon what it is now.
    try:
        async with httpx.AsyncClient(timeout=TIMEOUT_S) as client:
            response = await client.get(base + "/status")
            response.raise_for_status()
            status = response.json()
    except Exception as exc:  # noqa: BLE001
        logger.warning("turn_towards_person: head mode not confirmed: %s", exc)
        return "unknown"
    if isinstance(status, dict) and status.get("head_mode") == wanted_mode:
        return "accepted"
    return "unknown"


def _detail(response: Any) -> str:
    try:
        detail = response.json().get("detail", "")
    except Exception:  # noqa: BLE001
        return ""
    return detail if isinstance(detail, str) else ""
