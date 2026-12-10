"""Body catch-up: daemon hook.

An option of Pollen's face tracking (design in ``PLAN.md``): while tracking
runs, the body turns to catch up with the head, so the robot ends up facing
the person. Taken from the shelved ``turn-towards-person`` layer
(2026-12-08.6), behaviour unchanged, without its head mode:

* Input: the horizontal direction of stock tracking's own head aim (held while
  an app pauses tracking).
* Zone A / Zone B controller (``bcu_body_controller``) moves a body offset,
  added to whatever body angle the app or an animation asks for.
* Tracking off: the offset eases back to 0. Motors off: 0 at once.
* Live settings: ``enabled`` (default on), ``body_delay_s`` (default 1.5 s).

Requires the body-motor-igain layer (the body would stop 2-8° short; its
±120° clamp bounds the sum) and the face-loss-return layer (slow return to the
front after a face loss: a fast swing with the body following is a collision
risk). The layer manager enforces both.

Wrapped, on ``RobotBackend``, keeping the wrapped functions' attributes:

* ``step_head_tracking``: after the stock step, one control tick.
* ``update_target_head_joints_from_ik``: add the body offset before IK;
  applied after the I-gain layer, so its body clamp still bounds the sum.
* ``abstract.GotoMove``: a daemon move starts from the measured body yaw, which
  includes the offset; its start is taken back to the app's frame so nothing
  jumps and a move to "body 0" ends facing the person.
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

from bcu_core import Aim, BodyCentring

VERSION = "2026-12-08.1"
DEFAULT_BODY_DELAY_S = 1.5  # owner, robot trial 2026-12-08 (1 s and 2 s also tried)
MIN_BODY_DELAY_S, MAX_BODY_DELAY_S = 0.5, 4.0
MAX_TICK_S = 0.1
_MARKER = "__body_catch_up__"
ROUTE_PREFIX = "/api/layers/body-catch-up"

logger = logging.getLogger("reachy_mini.layers.body_catch_up")

_ORIGINAL: dict[tuple[Any, str], Any] = {}
_MISSING = object()
_STATE_ATTRIBUTE = "_body_catch_up_state"
_ACTIVE: dict[str, Any] = {}
_ADAPTER: dict[str, str] = {}
_ROUTERS: list[Any] = []
_STATE_LOCK = threading.Lock()


class _LayerState:
    """Per-backend state, shared by the control loop and the API thread."""

    def __init__(self, adapter: str) -> None:
        self.lock = threading.Lock()
        self.adapter = adapter
        self.enabled = True
        self.aim = Aim()
        self.body = BodyCentring()
        self.body.set_delay_s(DEFAULT_BODY_DELAY_S)
        self.ticks = 0
        self.errors = 0
        self.tracking = False
        self.paused = False
        self.motors_on = False
        self.loss_return = False
        self.aim_rad = 0.0
        self.offset_rad = 0.0

    def offset(self) -> float:
        with self.lock:
            return self.offset_rad

    def status(self) -> dict[str, Any]:
        with self.lock:
            sample = self.body.last_sample or {}
            return {
                "version": VERSION,
                "daemon_adapter": self.adapter,
                "settings": {
                    "enabled": self.enabled,
                    "body_delay_s": round(self.body.delay_s, 3),
                },
                "tracking": self.tracking,
                "paused": self.paused,
                "motors_on": self.motors_on,
                "face_loss_return": self.loss_return,
                "head_aim_deg": round(math.degrees(self.aim_rad), 2),
                "body_offset_deg": round(math.degrees(self.offset_rad), 2),
                "body_controller": sample.get("state"),
                "ticks": self.ticks,
                "errors": self.errors,
            }


def _state_of(backend: Any) -> _LayerState | None:
    return getattr(backend, _STATE_ATTRIBUTE, None)


def _ensure_state(backend: Any) -> _LayerState:
    state = _state_of(backend)
    if state is None:
        with _STATE_LOCK:  # the control loop and an API request may race here
            state = _state_of(backend)
            if state is None:
                state = _LayerState(_ADAPTER.get("name", "unknown"))
                setattr(backend, _STATE_ATTRIBUTE, state)
                _ACTIVE["state"] = state
    return state


def _stock_aim_yaw(backend: Any, adapter: str) -> float | None:
    """The horizontal direction of stock tracking's head aim, or None."""
    if adapter == "rpy":
        rpy = getattr(backend, "_tracking_aim_rpy", None)
        return None if rpy is None else float(rpy[2])
    aim = getattr(backend, "_tracking_aim", None)
    if aim is None:
        return None
    return math.atan2(float(aim[1, 0]), float(aim[0, 0]))


def _motors_on(backend: Any) -> bool:
    try:
        mode = backend.get_motor_control_mode()
    except Exception:  # noqa: BLE001 - unknown counts as off: nothing is turned
        return False
    value = getattr(mode, "value", mode)
    return str(value).lower() == "enabled"


def _tick(backend: Any, state: _LayerState, now: float) -> bool:
    """One control tick, after the stock tracking step. True if IK is needed."""
    motors_on = _motors_on(backend)
    with backend._tracking_lock:
        tracking = bool(getattr(backend, "_tracking_enabled", False))
        weight = float(getattr(backend, "_tracking_requested_weight", 0.0))
        seen = getattr(backend, "_last_face_seen", None)
        timeout = float(getattr(backend, "_tracking_lost_timeout", 2.0))
        stock_yaw = _stock_aim_yaw(backend, state.adapter)

    with state.lock:
        before = state.offset_rad
        state.ticks += 1
        state.motors_on = motors_on
        state.tracking = tracking
        state.paused = tracking and weight <= 0.0
        state.loss_return = tracking and seen is not None and now - float(seen) >= timeout

        if not motors_on:
            # Nothing can move: start again from the front, at once.
            state.aim.reset()
            state.body.reset()
            state.aim_rad = state.offset_rad = 0.0
            return before != 0.0

        # Where face tracking is turning the head (including its face-loss
        # return), held while an app pauses tracking; eased to the front when
        # tracking stops. No stock aim yet: hold, so nothing jumps.
        if not tracking:
            state.aim.release(now)
        elif not state.paused and stock_yaw is not None:
            state.aim.follow(stock_yaw)
        state.aim_rad = state.aim.value(now)

        if tracking and state.enabled:
            state.offset_rad = state.body.step(now, state.aim_rad)
        else:
            state.offset_rad = state.body.release(now)
        return state.offset_rad != before or state.offset_rad != 0.0


# ------------------------------------------------------------------ wrappers


def _wrap_step(original: Any) -> Any:
    @functools.wraps(original)
    def step_head_tracking(self: Any, *args: Any, **kwargs: Any) -> Any:
        result = original(self, *args, **kwargs)
        state = _ensure_state(self)
        try:
            if _tick(self, state, time.monotonic()):
                self.ik_required = True
        except Exception as exc:  # noqa: BLE001 - never stop the control loop
            state.errors += 1
            if state.errors <= 3:
                logger.exception("body-catch-up tick failed: %s", exc)
        return result

    return step_head_tracking


def _wrap_ik(original: Any) -> Any:
    @functools.wraps(original)
    def update_target_head_joints_from_ik(
        self: Any, pose: Any = None, body_yaw: Any = None, *args: Any, **kwargs: Any
    ) -> Any:
        state = _state_of(self)
        if state is None:
            return original(self, pose, body_yaw, *args, **kwargs)
        offset = state.offset()
        if offset != 0.0:
            if body_yaw is None:
                body_yaw = self.target_body_yaw if self.target_body_yaw is not None else 0.0
            body_yaw = float(body_yaw) + offset
        return original(self, pose, body_yaw, *args, **kwargs)

    return update_target_head_joints_from_ik


def _offset_goto_move(goto_move: type) -> type:
    class OffsetGotoMove(goto_move):  # type: ignore[misc, valid-type]
        """A daemon move whose body start is expressed in the app's frame."""

        def __init__(self, *args: Any, **kwargs: Any) -> None:
            state = _ACTIVE.get("state")
            if state is not None:
                offset = state.offset()
                body = kwargs.get("start_body_yaw")
                if body is not None and offset != 0.0:
                    kwargs["start_body_yaw"] = float(body) - offset
            super().__init__(*args, **kwargs)

    OffsetGotoMove.__name__ = goto_move.__name__
    OffsetGotoMove.__qualname__ = goto_move.__qualname__
    setattr(OffsetGotoMove, _MARKER, VERSION)
    return OffsetGotoMove


# -------------------------------------------------------------------- routes


def _backend_state(request: Any) -> _LayerState:
    backend = getattr(request.app.state.daemon, "backend", None)
    patched = _ACTIVE.get("class")
    if backend is None or patched is None or not isinstance(backend, patched):
        raise HTTPException(status_code=503, detail="body-catch-up is not running")
    return _ensure_state(backend)


def _add_routes(router: Any) -> None:
    async def status(request: Request) -> dict[str, Any]:
        return _backend_state(request).status()

    async def settings(request: Request) -> dict[str, Any]:
        state = _backend_state(request)
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            body = None
        allowed = {"enabled", "body_delay_s"}
        if not isinstance(body, dict) or not set(body) <= allowed:
            raise HTTPException(
                status_code=422, detail="expected any of: " + ", ".join(sorted(allowed))
            )
        # Validate the whole request first: a rejected request changes nothing.
        if "enabled" in body and not isinstance(body["enabled"], bool):
            raise HTTPException(status_code=422, detail="enabled must be true or false")
        delay = None
        if "body_delay_s" in body:
            delay = body["body_delay_s"]
            if isinstance(delay, bool) or not isinstance(delay, (int, float)):
                raise HTTPException(status_code=422, detail="body_delay_s must be a number")
            delay = float(delay)
            if not MIN_BODY_DELAY_S <= delay <= MAX_BODY_DELAY_S:
                raise HTTPException(
                    status_code=422,
                    detail=f"body_delay_s must be within {MIN_BODY_DELAY_S}-{MAX_BODY_DELAY_S}",
                )
        with state.lock:
            if "enabled" in body:
                state.enabled = body["enabled"]
            if delay is not None:
                state.body.set_delay_s(delay)
        return state.status()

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
    step = inspect.getsource(abstract.Backend.step_head_tracking)
    ik = inspect.getsource(abstract.Backend.update_target_head_joints_from_ik)
    goto = inspect.getsource(abstract.Backend.goto_target)
    for needed, source, what in (
        ("_last_face_seen", step, "step_head_tracking"),
        ("_tracking_lost_timeout", step, "step_head_tracking"),
        ("self._tracking_aim", step, "step_head_tracking"),
        ("body_yaw", ik, "update_target_head_joints_from_ik"),
        ("start_body_yaw=self.get_present_body_yaw()", goto, "goto_target"),
    ):
        if needed not in source:
            raise RuntimeError(f"stock {what} changed shape; body-catch-up must be reviewed")
    if "_tracking_aim_rpy" in step:
        return "rpy"
    if "_tracking_target_pose" in step:
        return "pose"
    raise RuntimeError("unknown tracking aim format; body-catch-up must be reviewed")


def _patch(owner: Any, name: str, replacement: Any) -> None:
    _ORIGINAL[(owner, name)] = owner.__dict__.get(name, _MISSING)
    if callable(replacement) and not isinstance(replacement, type):
        # Keep the wrapped function's attributes: other layers' verifiers read
        # their markers from the outermost wrapper.
        functools.update_wrapper(replacement, getattr(owner, name))
    setattr(replacement, _MARKER, VERSION)
    setattr(owner, name, replacement)


def _apply_to(backend_class: Any, abstract: Any, router: Any) -> None:
    _ADAPTER["name"] = _adapter_for(abstract)
    _ACTIVE["class"] = backend_class
    try:
        _patch(backend_class, "step_head_tracking", _wrap_step(backend_class.step_head_tracking))
        _patch(
            backend_class,
            "update_target_head_joints_from_ik",
            _wrap_ik(backend_class.update_target_head_joints_from_ik),
        )
        _patch(abstract, "GotoMove", _offset_goto_move(abstract.GotoMove))
        _add_routes(router)
        _ROUTERS.append(router)
    except Exception:
        revert()
        raise


def apply() -> None:
    """Install every wrapper and the routes, or none of them."""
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
