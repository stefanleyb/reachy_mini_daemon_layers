"""Face tracking tuning: daemon hook.

Two settings of Pollen's face tracking, chosen by the owner on the robot on
2026-12-08 (design in ``PLAN.md``), taken unchanged from the shelved
``turn-towards-person`` layer (2026-12-08.6):

* ``pitch_trim_deg``: how far below the face the head aims. Pollen's 15° (#1399)
  was tuned with the overstated 720p lens model; with the measured lens
  (camera-model layer) it became a full 15° and the robot looked at the mouth.
  Default 9°.
* ``follow_speed``: stock tracking's per-tick easing towards the face (1.15.1:
  ``_tracking_alpha``, #1619: ``_tracking_p``, both 0.15). With the measured
  lens the head no longer over-turns and felt less lively. Default 0.25.

Both are live through ``/api/layers/face-tracking-tuning/``. Nothing else
changes: no head mode, no body.

Wrapped (keeping the wrapped function's attributes, for other layers'
verifiers): ``RobotBackend.step_head_tracking``, only to set the follow speed
once on the backend before the first stock step.
"""

from __future__ import annotations

import functools
import inspect
import logging
import math
import threading
import time
from typing import Any

from fastapi import HTTPException, Request

VERSION = "2026-12-08.1"
DEFAULT_PITCH_TRIM_DEG = 9.0
MIN_PITCH_TRIM_DEG, MAX_PITCH_TRIM_DEG = 0.0, 20.0
DEFAULT_FOLLOW_SPEED = 0.25
MIN_FOLLOW_SPEED, MAX_FOLLOW_SPEED = 0.05, 0.5
_FOLLOW_ATTR = {"pose": "_tracking_alpha", "rpy": "_tracking_p"}
_MARKER = "__face_tracking_tuning__"
ROUTE_PREFIX = "/api/layers/face-tracking-tuning"

logger = logging.getLogger("reachy_mini.layers.face_tracking_tuning")

_ORIGINAL: dict[tuple[Any, str], Any] = {}
_MISSING = object()
_ACTIVE: dict[str, Any] = {}
_ADAPTER: dict[str, str] = {}
_ROUTERS: list[Any] = []
_STATE_ATTRIBUTE = "_face_tracking_tuning_state"
_STATE_LOCK = threading.Lock()


class _State:
    def __init__(self) -> None:
        self.follow_speed = DEFAULT_FOLLOW_SPEED


def pitch_trim_deg() -> float | None:
    abstract = _ACTIVE.get("abstract")
    value = getattr(abstract, "_TRACKING_PITCH_TRIM_RAD", None)
    return None if value is None else round(math.degrees(float(value)), 3)


def _set_pitch_trim_deg(value: float) -> None:
    abstract = _ACTIVE.get("abstract")
    if abstract is None or not hasattr(abstract, "_TRACKING_PITCH_TRIM_RAD"):
        raise RuntimeError("this daemon has no tracking pitch trim")
    key = (abstract, "_TRACKING_PITCH_TRIM_RAD")
    if key not in _ORIGINAL:
        _ORIGINAL[key] = abstract.__dict__.get("_TRACKING_PITCH_TRIM_RAD", _MISSING)
    abstract._TRACKING_PITCH_TRIM_RAD = math.radians(float(value))


def _ensure_state(backend: Any) -> _State:
    state = getattr(backend, _STATE_ATTRIBUTE, None)
    if state is None:
        with _STATE_LOCK:  # the control loop and an API request may race here
            state = getattr(backend, _STATE_ATTRIBUTE, None)
            if state is None:
                state = _State()
                with backend._tracking_lock:
                    setattr(backend, _FOLLOW_ATTR[_ADAPTER["name"]], state.follow_speed)
                setattr(backend, _STATE_ATTRIBUTE, state)
    return state


def _status(state: _State) -> dict[str, Any]:
    return {
        "version": VERSION,
        "daemon_adapter": _ADAPTER.get("name"),
        "settings": {
            "pitch_trim_deg": pitch_trim_deg(),
            "follow_speed": state.follow_speed,
        },
    }


# ------------------------------------------------------------------ wrappers


def _wrap_step(original: Any) -> Any:
    @functools.wraps(original)
    def step_head_tracking(self: Any, *args: Any, **kwargs: Any) -> Any:
        try:
            _ensure_state(self)
        except Exception as exc:  # noqa: BLE001 - never stop the control loop
            logger.error("face-tracking-tuning: follow speed not set (%s)", exc)
        return original(self, *args, **kwargs)

    return step_head_tracking


# -------------------------------------------------------------------- routes


def _backend_state(request: Any) -> tuple[Any, _State]:
    backend = getattr(request.app.state.daemon, "backend", None)
    patched = _ACTIVE.get("class")
    if backend is None or patched is None or not isinstance(backend, patched):
        raise HTTPException(status_code=503, detail="face-tracking-tuning is not running")
    return backend, _ensure_state(backend)


def _add_routes(router: Any) -> None:
    async def status(request: Request) -> dict[str, Any]:
        _, state = _backend_state(request)
        return _status(state)

    async def settings(request: Request) -> dict[str, Any]:
        backend, state = _backend_state(request)
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            body = None
        allowed = {"pitch_trim_deg", "follow_speed"}
        if not isinstance(body, dict) or not set(body) <= allowed:
            raise HTTPException(
                status_code=422, detail="expected any of: " + ", ".join(sorted(allowed))
            )

        def number(name: str, low: float, high: float) -> float:
            value = body[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise HTTPException(status_code=422, detail=f"{name} must be a number")
            value = float(value)
            if not low <= value <= high:
                raise HTTPException(status_code=422, detail=f"{name} must be within {low}-{high}")
            return value

        # Validate the whole request first: a rejected request changes nothing.
        trim = number("pitch_trim_deg", MIN_PITCH_TRIM_DEG, MAX_PITCH_TRIM_DEG) if "pitch_trim_deg" in body else None
        speed = number("follow_speed", MIN_FOLLOW_SPEED, MAX_FOLLOW_SPEED) if "follow_speed" in body else None
        if trim is not None:
            _set_pitch_trim_deg(trim)
        if speed is not None:
            with backend._tracking_lock:
                state.follow_speed = speed
                setattr(backend, _FOLLOW_ATTR[_ADAPTER["name"]], speed)
        return _status(state)

    for path, handler, method in (("/status", status, "GET"), ("/settings", settings, "POST")):
        setattr(handler, _MARKER, VERSION)
        router.add_api_route(ROUTE_PREFIX + path, handler, methods=[method])


def _remove_routes(router: Any) -> None:
    router.routes[:] = [
        route for route in router.routes
        if not getattr(getattr(route, "endpoint", None), _MARKER, None)
    ]


# --------------------------------------------------------------------- apply


def _adapter_for(abstract: Any) -> str:
    """Pick the daemon-version adapter, or refuse an unknown daemon."""
    init = inspect.getsource(abstract.Backend.__init__)
    if not hasattr(abstract, "_TRACKING_PITCH_TRIM_RAD"):
        raise RuntimeError("no _TRACKING_PITCH_TRIM_RAD; face-tracking-tuning must be reviewed")
    if "self._tracking_p =" in init:
        return "rpy"
    if "self._tracking_alpha =" in init:
        return "pose"
    raise RuntimeError("unknown tracking speed attribute; face-tracking-tuning must be reviewed")


def _patch(owner: Any, name: str, replacement: Any) -> None:
    _ORIGINAL[(owner, name)] = owner.__dict__.get(name, _MISSING)
    functools.update_wrapper(replacement, getattr(owner, name))
    setattr(replacement, _MARKER, VERSION)
    setattr(owner, name, replacement)


def _apply_to(backend_class: Any, abstract: Any, router: Any) -> None:
    _ADAPTER["name"] = _adapter_for(abstract)
    _ACTIVE["class"] = backend_class
    _ACTIVE["abstract"] = abstract
    try:
        _patch(backend_class, "step_head_tracking", _wrap_step(backend_class.step_head_tracking))
        _set_pitch_trim_deg(DEFAULT_PITCH_TRIM_DEG)
        _add_routes(router)
        _ROUTERS.append(router)
    except Exception:
        revert()
        raise


def apply() -> None:
    """Install the wrapper, the trim and the routes, or none of them."""
    if _ORIGINAL:
        return  # idempotent
    from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
    from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
    from reachy_mini.daemon.backend.robot.backend import (  # type: ignore[import-untyped]
        RobotBackend,
    )

    _apply_to(RobotBackend, abstract, sdk_ws.router)


def revert() -> None:
    """Restore everything (primarily for isolated tests)."""
    for router in _ROUTERS:
        _remove_routes(router)
    _ROUTERS.clear()
    for (owner, name), original in reversed(list(_ORIGINAL.items())):
        if original is _MISSING:
            delattr(owner, name)
        else:
            setattr(owner, name, original)
    _ORIGINAL.clear()
    _ACTIVE.clear()
    _ADAPTER.clear()


def is_applied() -> bool:
    return bool(_ORIGINAL)
