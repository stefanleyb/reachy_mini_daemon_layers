"""Turn towards the person: daemon hook.

One layer with a shared core and two ways of moving the head (owner
decisions, 2026-12-03 to 2026-12-05; design in ``PLAN.md``):

* Shared core, whenever head tracking is on: the camera's sightings of the
  person (read from the stock tracker's target, never changing how stock
  tracking moves the head) feed a person estimate and the aim; the body
  centres on the aim with the accepted Zone A / Zone B controller, as an
  offset added to whatever body angle the app or an animation asks for.
* Head, as the app chooses: Pollen's face tracking, unchanged ("track my
  face"), or this layer's horizontal turn towards the aim ("turn towards the
  person"), chosen through ``/api/layers/turn-towards-person/``.

Wrapped, all on ``RobotBackend`` like the other layers and keeping the
wrapped functions' attributes (other layers' verifier markers):

* ``step_head_tracking``: after the stock step, read the sighting, update the
  estimate, aim and body offset (one tick).
* ``update_target_head_joints_from_ik``: compose the head turn (turn mode) and
  add the body offset before IK; outermost, so the I-gain layer's body clamp
  still bounds the sum.
* ``enable_head_tracking``: a fresh stock enable selects "track my face"
  (last request wins); weight-only changes keep the mode.
* ``abstract.GotoMove``: a daemon move starts from the measured pose, which
  already includes the turn and the offset; its start is taken back to the
  app frame so the move plays around the aim and nothing jumps.

Sleep and wake: going to sleep disables tracking, so the aim and the offset
ease back to the front while the sleep move plays and it ends at the sleep
pose. Motors off resets everything to 0 at once (nothing can move).
"""

from __future__ import annotations

import functools
import inspect
import logging
import math
import threading
import time
from typing import Any

import numpy as np
from fastapi import HTTPException, Request

from ttp_core import (
    CAMERA_PRECISION_DEG,
    Aim,
    BodyCentring,
    Observation,
    PersonEstimate,
    min_jerk,
)

VERSION = "2026-12-08.3"
# How far below the face stock tracking aims the head. Pollen's 15 degrees was
# tuned by feel with the overstated 720p lens model (#1627), which made it about
# 9 degrees in reality; with the measured lens (camera-model layer) it became a
# full 15 and the robot looked at the mouth (owner, 2026-12-08). Adjustable live.
DEFAULT_PITCH_TRIM_DEG = 9.0
MIN_PITCH_TRIM_DEG, MAX_PITCH_TRIM_DEG = 0.0, 20.0
# Stock tracking's per-tick easing of the head towards the face (1.15.1:
# _tracking_alpha, #1619: _tracking_p, both 0.15). With the measured lens the
# head no longer over-turns by about 35 %, which felt less lively; the owner
# chose 0.25 on the robot (2026-12-08). Adjustable live.
DEFAULT_FOLLOW_SPEED = 0.25
MIN_FOLLOW_SPEED, MAX_FOLLOW_SPEED = 0.05, 0.5
_FOLLOW_ATTR = {"pose": "_tracking_alpha", "rpy": "_tracking_p"}
_MARKER = "__turn_towards_person__"
ROUTE_PREFIX = "/api/layers/turn-towards-person"

MODE_SWITCH_S = 0.5
"""Cross-fade between the stock head and the turned head when the mode changes."""

HEAD_RESUME_S = 0.3
"""Head turn fade-in when an app resumes tracking after a pause. A pause
itself passes the app's pose through at once: the Conversation app anchors its
expressions on the measured head, which already includes the turn."""

MAX_TICK_S = 0.1

TRACK, TURN = "track", "turn"

logger = logging.getLogger("reachy_mini.layers.turn_towards_person")

_ORIGINAL: dict[tuple[Any, str], Any] = {}
_MISSING = object()
_STATE_ATTRIBUTE = "_turn_towards_person_state"
_ACTIVE: dict[str, Any] = {}  # "state": the robot backend's _LayerState
_OWN_CALL = threading.local()
_ADAPTER: dict[str, str] = {}
_ROUTERS: list[Any] = []
_STATE_LOCK = threading.Lock()


# --------------------------------------------------------------------- state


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


class _LayerState:
    """Per-backend state, shared by the control loop and the API thread."""

    def __init__(self, adapter: str) -> None:
        self.lock = threading.Lock()
        self.adapter = adapter
        self.mode = TRACK
        self.body_centring = True
        self.follow_speed: float | None = None  # None: the daemon's own value
        self.estimate = PersonEstimate()
        self.aim = Aim()
        self.body = BodyCentring()
        self.mode_blend = 0.0  # 0: stock head, 1: turned head (linear ramp)
        self.head_weight = 0.0  # 0 during an app pause (linear ramp up)
        self.prev_face_seen: float | None = None
        self.last_tick: float | None = None
        self.sightings = 0
        self.ticks = 0
        self.errors = 0
        self.tracking = False
        self.paused = False
        self.motors_on = False
        self.loss_return = False
        # Applied on the last tick, read by the IK wrapper and GotoMove.
        self.aim_rad = 0.0
        self.head_turn_rad = 0.0  # full turn of the turned head
        self.blend = 0.0  # eased mode_blend
        self.offset_rad = 0.0

    def applied(self) -> tuple[float, float, float]:
        with self.lock:
            return self.head_turn_rad, self.blend, self.offset_rad

    def status(self, now: float) -> dict[str, Any]:
        with self.lock:
            est = self.estimate.current()
            sample = self.body.last_sample or {}
            return {
                "version": VERSION,
                "daemon_adapter": self.adapter,
                "head_mode": "turn towards the person" if self.mode == TURN else "track my face",
                "tracking": self.tracking,
                "paused": self.paused,
                "motors_on": self.motors_on,
                "settings": {
                    "body_centring": self.body_centring,
                    "pitch_trim_deg": pitch_trim_deg(),
                    "follow_speed": self.follow_speed,
                },
                "person": None if est is None else {
                    "source": est.source,
                    "azimuth_deg": round(math.degrees(est.azimuth_rad), 2),
                    "age_s": round(now - est.time, 3),
                },
                "aim_deg": round(math.degrees(self.aim_rad), 2),
                "aim_target_deg": round(math.degrees(self.aim.target_rad), 2),
                "head_turn_deg": round(math.degrees(self.head_turn_rad * self.blend), 2),
                "body_offset_deg": round(math.degrees(self.offset_rad), 2),
                "body_controller": sample.get("state"),
                "face_loss_return": self.loss_return,
                "sightings": self.sightings,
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
                attr = _FOLLOW_ATTR.get(state.adapter)
                if attr is not None and hasattr(backend, attr):
                    setattr(backend, attr, DEFAULT_FOLLOW_SPEED)
                    state.follow_speed = DEFAULT_FOLLOW_SPEED
                setattr(backend, _STATE_ATTRIBUTE, state)
                _ACTIVE["state"] = state
    return state


# ------------------------------------------------------------------ geometry


def _rotate_z(pose: np.ndarray, angle: float) -> np.ndarray:
    """Turn a world-frame pose (orientation and position) about the vertical."""
    if angle == 0.0:
        return pose
    c, s = math.cos(angle), math.sin(angle)
    rz = np.array(
        [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    )
    return rz @ pose


def _target_azimuth(backend: Any, adapter: str) -> float | None:
    """The stock tracking target's horizontal direction, per daemon version."""
    if adapter == "rpy":  # Pollen's #1619: (roll, pitch, yaw), extrinsic xyz
        rpy = getattr(backend, "_tracking_target_rpy", None)
        return None if rpy is None else float(rpy[2])
    target = getattr(backend, "_tracking_target_pose", None)  # 1.15.1: 4x4
    if target is None:
        return None
    return math.atan2(float(target[1, 0]), float(target[0, 0]))


def _stock_aim_yaw(backend: Any, adapter: str) -> float | None:
    """The horizontal direction of stock tracking's head aim, or None.

    This is where Pollen's face tracking is turning the head right now: the
    detection, its smoothing and the follow speed are all stock.
    """
    if adapter == "rpy":
        rpy = getattr(backend, "_tracking_aim_rpy", None)
        return None if rpy is None else float(rpy[2])
    aim = getattr(backend, "_tracking_aim", None)
    if aim is None:
        return None
    return math.atan2(float(aim[1, 0]), float(aim[0, 0]))


def _pin_stock_aim_yaw(backend: Any, adapter: str, yaw: float) -> None:
    """Keep the stock head aim at ``yaw`` (horizontally) while the person is lost.

    In "turn towards the person" the robot keeps facing where the person was;
    holding the stock aim there too means tracking resumes from that direction
    when the face comes back, instead of from the front.
    """
    if adapter == "rpy":
        rpy = getattr(backend, "_tracking_aim_rpy", None)
        if rpy is not None:
            backend._tracking_aim_rpy = (rpy[0], rpy[1], yaw)
            pose = getattr(backend, "_tracking_aim", None)
            if pose is not None:
                current = math.atan2(float(pose[1, 0]), float(pose[0, 0]))
                backend._tracking_aim = _rotate_z(np.asarray(pose), yaw - current)
        return
    pose = getattr(backend, "_tracking_aim", None)
    if pose is not None:
        current = math.atan2(float(pose[1, 0]), float(pose[0, 0]))
        backend._tracking_aim = _rotate_z(np.asarray(pose), yaw - current)


def _motors_on(backend: Any) -> bool:
    try:
        mode = backend.get_motor_control_mode()
    except Exception:  # noqa: BLE001 - unknown counts as off: nothing is turned
        return False
    value = getattr(mode, "value", mode)
    return str(value).lower() == "enabled"


# The folded sleep pose holds the head 44 mm below the awake height (Pollen's
# SLEEP_HEAD_POSE); awake poses stay near 0. Half-way out is the least the
# layer accepts as "head clear of the body" before it starts anything.
HEAD_CLEAR_MIN_Z_M = -0.022


def _wake_refusal(backend: Any) -> str | None:
    """Why the robot is not ready to start head behaviour, or None.

    A daemon-side check of the workspace wake rule: motors enabled, no move
    (such as the wake-up motion) still running, and the measured head out of
    the folded position. It does not replace the operator's own check that
    the head is clear of the body.
    """
    try:
        mode = backend.get_motor_control_mode()
    except Exception as exc:  # noqa: BLE001
        return f"motor mode cannot be read ({exc})"
    value = str(getattr(mode, "value", mode)).lower()
    if value != "enabled":
        return f"motors are {value}, not enabled: wake the robot first"
    if bool(getattr(backend, "is_move_running", False)):
        return "a move is still running (wake-up in progress?): try again when it ends"
    try:
        pose = np.asarray(backend.get_present_head_pose(), dtype=np.float64)
        height = float(pose[2, 3])
    except Exception as exc:  # noqa: BLE001
        return f"head position cannot be read ({exc})"
    if not math.isfinite(height) or height < HEAD_CLEAR_MIN_Z_M:
        return (
            f"the head is not clear of the body (height {height * 1000:.0f} mm, "
            "folded is -44 mm): wake the robot first"
        )
    return None


# ---------------------------------------------------------------------- tick


def _ramp(value: float, target: float, rate: float, dt: float) -> float:
    step = rate * dt
    if value < target:
        return min(target, value + step)
    return max(target, value - step)


def _tick(backend: Any, state: _LayerState, now: float) -> bool:
    """One control tick, after the stock tracking step. True if IK is needed."""
    motors_on = _motors_on(backend)
    with backend._tracking_lock:
        tracking = bool(getattr(backend, "_tracking_enabled", False))
        weight = float(getattr(backend, "_tracking_requested_weight", 0.0))
        seen = getattr(backend, "_last_face_seen", None)
        timeout = float(getattr(backend, "_tracking_lost_timeout", 2.0))
        azimuth = _target_azimuth(backend, state.adapter)
        stock_yaw = _stock_aim_yaw(backend, state.adapter)
    loss_return = tracking and seen is not None and now - float(seen) >= timeout

    with state.lock:
        before = (state.head_turn_rad, state.blend, state.offset_rad)
        dt = 0.0 if state.last_tick is None else max(0.0, min(now - state.last_tick, MAX_TICK_S))
        state.last_tick = now
        state.ticks += 1
        state.motors_on = motors_on
        state.tracking = tracking
        state.paused = tracking and weight <= 0.0
        state.loss_return = loss_return

        if not motors_on:
            # Nothing can move: start again from the front, at once.
            state.estimate.clear()
            state.aim.reset()
            state.body.reset()
            state.prev_face_seen = seen
            state.aim_rad = state.head_turn_rad = state.offset_rad = 0.0
            return before != (state.head_turn_rad, state.blend, state.offset_rad)

        # 1. Camera source: a new sighting is a new face time on a live target
        # (the stock reset to the front after a loss is not a sighting).
        if (
            seen is not None
            and seen != state.prev_face_seen
            and azimuth is not None
            and not loss_return
        ):
            state.estimate.add(
                Observation(
                    "camera", now, azimuth, math.radians(CAMERA_PRECISION_DEG)
                )
            )
            state.sightings += 1
        state.prev_face_seen = seen

        # 2-3. Aim: the horizontal direction of Pollen's own head aim, so the
        # turn is exactly as fast and precise as face tracking (owner,
        # 2026-12-08): no tolerance, no separate re-aim. Held while paused, and
        # in "turn towards the person" also while the person is lost.
        hold_lost = state.mode == TURN and loss_return
        if not tracking:
            state.estimate.clear()
            state.aim.release(now)
        elif state.paused:
            pass
        elif hold_lost:
            with backend._tracking_lock:
                _pin_stock_aim_yaw(backend, state.adapter, state.aim.value(now))
        elif stock_yaw is not None:
            state.aim.follow(stock_yaw)
        state.aim_rad = state.aim.value(now)

        # 4. Body: centred on the aim while tracking, eased back to 0 otherwise.
        if tracking and state.body_centring:
            state.offset_rad = state.body.step(now, state.aim_rad)
        else:
            state.offset_rad = state.body.release(now)

        # 4. Head: turn mode cross-fade, pause pass-through.
        state.mode_blend = _ramp(
            state.mode_blend, 1.0 if state.mode == TURN else 0.0, 1.0 / MODE_SWITCH_S, dt
        )
        if state.paused:
            state.head_weight = 0.0
        else:
            state.head_weight = _ramp(state.head_weight, 1.0, 1.0 / HEAD_RESUME_S, dt)
        state.blend = min_jerk(state.mode_blend)
        state.head_turn_rad = min_jerk(state.head_weight) * state.aim_rad

        after = (state.head_turn_rad, state.blend, state.offset_rad)
        return (
            after != before
            or state.offset_rad != 0.0
            or (state.blend > 0.0 and state.head_turn_rad != 0.0)
        )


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
                logger.exception("turn-towards-person tick failed: %s", exc)
        return result

    return step_head_tracking


def _wrap_ik(original: Any, linear_pose_interpolation: Any) -> Any:
    @functools.wraps(original)
    def update_target_head_joints_from_ik(
        self: Any, pose: Any = None, body_yaw: Any = None, *args: Any, **kwargs: Any
    ) -> Any:
        state = _state_of(self)
        if state is None:
            return original(self, pose, body_yaw, *args, **kwargs)
        head_turn, blend, offset = state.applied()
        if pose is None:
            pose = self.target_head_pose if self.target_head_pose is not None else np.eye(4)
        if body_yaw is None:
            body_yaw = self.target_body_yaw if self.target_body_yaw is not None else 0.0
        body_yaw = float(body_yaw) + offset
        if blend <= 0.0:
            # Pollen's head behaviour, untouched; only the body offset is added.
            return original(self, pose, body_yaw, *args, **kwargs)

        turned = _rotate_z(pose, head_turn)
        if blend < 1.0:
            # Mode switch: cross-fade from what the stock blend would give.
            stock = pose
            aim = self._tracking_aim
            weight = self._tracking_weight
            if aim is not None and weight > 0.0:
                stock = linear_pose_interpolation(pose, aim, min(max(weight, 0.0), 1.0))
            turned = linear_pose_interpolation(stock, turned, blend)
        # The stock face aim must not be blended in on top of the turn. All its
        # writers hold the tracking lock, so the saved weight cannot be lost.
        with self._tracking_lock:
            saved = self._tracking_weight
            self._tracking_weight = 0.0
            try:
                return original(self, turned, body_yaw, *args, **kwargs)
            finally:
                self._tracking_weight = saved

    return update_target_head_joints_from_ik


def _wrap_enable(original: Any) -> Any:
    @functools.wraps(original)
    def enable_head_tracking(self: Any, weight: float = 1.0, *args: Any, **kwargs: Any) -> Any:
        was_on = bool(getattr(self, "_tracking_enabled", False))
        result = original(self, weight, *args, **kwargs)
        state = _ensure_state(self)
        if result and not was_on and not getattr(_OWN_CALL, "active", False):
            with state.lock:
                state.mode = TRACK  # a fresh stock enable: "track my face"
        return result

    return enable_head_tracking


def _unturned_goto_move(goto_move: type) -> type:
    class UnturnedGotoMove(goto_move):  # type: ignore[misc, valid-type]
        """A daemon move whose start is expressed in the app's frame."""

        def __init__(self, *args: Any, **kwargs: Any) -> None:
            state = _ACTIVE.get("state")
            if state is not None:
                head_turn, blend, offset = state.applied()
                start = kwargs.get("start_head_pose")
                if start is not None and blend > 0.0 and head_turn != 0.0:
                    kwargs["start_head_pose"] = _rotate_z(
                        np.asarray(start, dtype=np.float64), -head_turn * blend
                    )
                body = kwargs.get("start_body_yaw")
                if body is not None and offset != 0.0:
                    kwargs["start_body_yaw"] = float(body) - offset
            super().__init__(*args, **kwargs)

    UnturnedGotoMove.__name__ = goto_move.__name__
    UnturnedGotoMove.__qualname__ = goto_move.__qualname__
    setattr(UnturnedGotoMove, _MARKER, VERSION)
    return UnturnedGotoMove


# -------------------------------------------------------------------- routes


def _backend_state(request: Any) -> tuple[Any, _LayerState]:
    backend = getattr(request.app.state.daemon, "backend", None)
    patched = _ACTIVE.get("class")
    state = None
    if backend is not None and patched is not None and isinstance(backend, patched):
        state = _ensure_state(backend)  # usable before the first control tick
    if state is None:
        raise HTTPException(status_code=503, detail="turn-towards-person is not running")
    return backend, state


def _add_routes(router: Any) -> None:
    # Request is imported at module level: with postponed annotations FastAPI
    # resolves the handlers' type hints in this module's globals.
    async def status(request: Request) -> dict[str, Any]:
        _, state = _backend_state(request)
        return state.status(time.monotonic())

    async def enable(request: Request) -> dict[str, Any]:
        """Head mode "turn towards the person"; starts tracking if it is off.

        Refused (409, nothing changed) unless the robot is awake.
        """
        backend, state = _backend_state(request)
        refusal = _wake_refusal(backend)
        if refusal is not None:
            raise HTTPException(status_code=409, detail=refusal)
        with state.lock:
            state.mode = TURN
        if not getattr(backend, "_tracking_enabled", False):
            _OWN_CALL.active = True
            try:
                started = backend.enable_head_tracking(1.0)
            finally:
                _OWN_CALL.active = False
            if not started:
                with state.lock:
                    state.mode = TRACK
                raise HTTPException(status_code=409, detail="head tracking cannot start (no camera)")
        return state.status(time.monotonic())

    async def disable(request: Request) -> dict[str, Any]:
        """Back to Pollen's face tracking for the head; tracking stays as it is."""
        _, state = _backend_state(request)
        with state.lock:
            state.mode = TRACK
        return state.status(time.monotonic())

    async def settings(request: Request) -> dict[str, Any]:
        backend, state = _backend_state(request)
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            body = None
        allowed = {"body_centring", "pitch_trim_deg", "follow_speed"}
        if not isinstance(body, dict) or not set(body) <= allowed:
            raise HTTPException(
                status_code=422,
                detail="expected any of: " + ", ".join(sorted(allowed)),
            )

        def number(name: str, low: float, high: float) -> float:
            value = body[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise HTTPException(status_code=422, detail=f"{name} must be a number")
            value = float(value)
            if not low <= value <= high:
                raise HTTPException(status_code=422, detail=f"{name} must be within {low}-{high}")
            return value

        trim = number("pitch_trim_deg", MIN_PITCH_TRIM_DEG, MAX_PITCH_TRIM_DEG) if "pitch_trim_deg" in body else None
        speed = number("follow_speed", MIN_FOLLOW_SPEED, MAX_FOLLOW_SPEED) if "follow_speed" in body else None
        # Validate the whole request first: a rejected request changes nothing.
        if "body_centring" in body and not isinstance(body["body_centring"], bool):
            raise HTTPException(status_code=422, detail="body_centring must be true or false")
        with state.lock:
            if "body_centring" in body:
                state.body_centring = body["body_centring"]
            if speed is not None:
                state.follow_speed = speed
        if trim is not None:
            _set_pitch_trim_deg(trim)
        if speed is not None:
            with backend._tracking_lock:
                setattr(backend, _FOLLOW_ATTR[state.adapter], speed)
        return state.status(time.monotonic())

    for path, handler, method in (
        ("/status", status, "GET"),
        ("/enable", enable, "POST"),
        ("/disable", disable, "POST"),
        ("/settings", settings, "POST"),
    ):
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
        ("self._tracking_aim", ik, "update_target_head_joints_from_ik"),
        ("self._tracking_weight", ik, "update_target_head_joints_from_ik"),
        ("start_head_pose=self.get_present_head_pose()", goto, "goto_target"),
        ("start_body_yaw=self.get_present_body_yaw()", goto, "goto_target"),
    ):
        if needed not in source:
            raise RuntimeError(f"stock {what} changed shape; turn-towards-person must be reviewed")
    if "_tracking_target_rpy" in step:
        return "rpy"
    if "_tracking_target_pose" in step:
        return "pose"
    raise RuntimeError("unknown tracking target format; turn-towards-person must be reviewed")


def _patch(owner: Any, name: str, replacement: Any) -> None:
    _ORIGINAL[(owner, name)] = owner.__dict__.get(name, _MISSING)
    if callable(replacement) and not isinstance(replacement, type):
        # Keep the wrapped function's attributes: other layers' verifiers read
        # their markers from the outermost wrapper.
        functools.update_wrapper(replacement, getattr(owner, name))
    setattr(replacement, _MARKER, VERSION)
    setattr(owner, name, replacement)


def _apply_to(backend_class: Any, abstract: Any, router: Any) -> None:
    from reachy_mini.utils.interpolation import (  # type: ignore[import-untyped]
        linear_pose_interpolation,
    )

    _ADAPTER["name"] = _adapter_for(abstract)
    _ACTIVE["class"] = backend_class
    try:
        _patch(backend_class, "step_head_tracking", _wrap_step(backend_class.step_head_tracking))
        _patch(
            backend_class,
            "update_target_head_joints_from_ik",
            _wrap_ik(backend_class.update_target_head_joints_from_ik, linear_pose_interpolation),
        )
        _patch(backend_class, "enable_head_tracking", _wrap_enable(backend_class.enable_head_tracking))
        _patch(abstract, "GotoMove", _unturned_goto_move(abstract.GotoMove))
        _ACTIVE["abstract"] = abstract
        _set_pitch_trim_deg(DEFAULT_PITCH_TRIM_DEG)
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


def patched_attributes() -> list[tuple[Any, str]]:
    return list(_ORIGINAL)
