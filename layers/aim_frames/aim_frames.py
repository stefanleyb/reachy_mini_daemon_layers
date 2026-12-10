"""Aim frames: daemon hook (steps 1 and 2 of the plan in ``PLAN.md``).

The owner's specification (2026-12-09): the daemon remembers where the person's
face is (the *face aim*), derives the same direction with the head level (the
*level aim*), and plays the app's head poses in one of three frames:

* ``absolute``: stock behaviour, untouched (the default);
* ``centred``: the app's pose is played around the face aim
  (head = face aim ∘ app pose; a nod stays a nod, made while facing the face);
* ``towards``: the app's pose is turned horizontally to face the level aim;
  up/down and tilt stay exactly the app's.

Scope: one frame for every command, chosen through
``/api/layers/aim-frames/settings``. Not yet: the per-command flag and the
compression into the reachable zone (steps 3 and 4).

Moves (step 2). A move is in progress while the daemon plays a timed move
(Pollen's ``is_move_running``: gotos, recorded moves, emotions) or while the
"I'm in control" lease is renewed (``POST /api/layers/aim-frames/control``;
it lapses ``lease_s`` after the last renewal):

* relative frames: a face lost during a move is held until the move ends, and
  for ``search_s`` after it; only then does stock's face-loss return run. The
  layer does this by keeping stock's "face last seen" time from expiring
  (a face already lost before the move is not brought back);
* ``absolute``: face tracking is stopped for the move as if the app had paused
  it (the head plays exactly the movement given), then resumes as after a
  pause, from where the head is.

The face aim is stock face tracking's own aim (detection, smoothing, follow
speed, the 2 s face-loss return and the hand-back are all stock, slowed by
face-loss-return). The layer only adds memory:

* stock aim present → the face aim follows it;
* stock aim cleared while tracking is on (an app paused tracking, or the
  hand-back finished) → the face aim is held;
* tracking off → the face aim glides back to the centre aim at 40°/s;
* motors off → everything back to ``absolute`` and the centre aim, at once.

When stock tracking starts a new aim (after a pause), it starts from the
measured head, which in a relative frame includes the app's own movement; the
layer starts it from the held face aim instead, so nothing jumps.

Frame changes cross-fade over 0.5 s. Daemon scripted moves (wake up, going to
sleep, reset) switch back to ``absolute`` at once, keeping the head where it is.

Per command (step 4): a message may carry ``"frame"`` and ``"in_control": true`` next
to Pollen's ``type``. Pollen's readers drop unknown fields, so they are read from the
raw message (``/ws/sdk`` and WebRTC) and applied when Pollen's command processing starts
on that same command. Head commands without ``frame`` use the default frame (the
settings route); ``in_control`` renews the lease on streamed movement commands.

Wrapped, keeping the wrapped functions' attributes (other layers' verifiers):

* ``step_head_tracking``: after the stock step, one tick of the layer;
* ``update_target_head_joints_from_ik``: compose the frame before IK (the
  stock face aim is not blended in on top);
* ``_quiesce_aim_sources`` and ``wake_up``: back to ``absolute``;
* ``abstract.GotoMove``: a daemon move starts from the measured pose, which
  includes the frame; its start is taken back to the app's frame;
* ``ws_server.message_adapter``, ``commands.command_adapter``,
  ``CommandServer.process_command`` and ``WSServer._handle_task_request``: step 4.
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

VERSION = "2026-12-10.1"
FRAMES = ("absolute", "centred", "towards")
FRAME_SWITCH_S = 0.5
CENTRE_SPEED_DEG_S = 40.0  # same cap as face-loss-return
MAX_TICK_S = 0.1
SEARCH_S = 2.0  # owner G: after a move, how long to look for the face before the centre
LEASE_S = 0.5  # owner I: "I'm in control" lapses this long after its last renewal
SETTING_RANGES = {"search_s": (0.0, 10.0), "lease_s": (0.1, 5.0)}
_MARKER = "__aim_frames__"
ROUTE_PREFIX = "/api/layers/aim-frames"

logger = logging.getLogger("reachy_mini.layers.aim_frames")

_ORIGINAL: dict[tuple[Any, str], Any] = {}
_MISSING = object()
_STATE_ATTRIBUTE = "_aim_frames_state"
_ACTIVE: dict[str, Any] = {}
_ADAPTER: dict[str, str] = {}
_ROUTERS: list[Any] = []
_STATE_LOCK = threading.Lock()
# Step 4: the fields read from the raw message, kept next to the command Pollen
# built from it until Pollen's command processing starts on that same command.
_PENDING = threading.local()
HEAD_COMMANDS = ("set_target", "set_full_target", "goto_target")
STREAMED_COMMANDS = ("set_target", "set_full_target", "set_head_joints", "set_body_yaw", "set_antennas")
FLAG_COUNTERS = ("frame_applied", "back_to_default", "in_control", "invalid", "motors_off", "move_running", "not_applicable")


# ------------------------------------------------------------------ geometry


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def yaw_of(rotation: np.ndarray) -> float:
    """Horizontal direction of a rotation (extrinsic xyz yaw)."""
    return math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))


def _rpy(rotation: np.ndarray) -> tuple[float, float, float]:
    """Extrinsic xyz (roll, pitch, yaw), as Pollen's ``_pose_rpy``."""
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
    return roll, pitch, yaw_of(rotation)


def _angle_between(a: np.ndarray, b: np.ndarray) -> float:
    cos = (float(np.trace(a.T @ b)) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, cos)))


def _slerp_towards(a: np.ndarray, b: np.ndarray, max_angle: float) -> np.ndarray:
    """Rotate ``a`` towards ``b`` by at most ``max_angle`` (radians)."""
    angle = _angle_between(a, b)
    if angle <= max_angle or angle < 1e-12:
        return b.copy()
    relative = a.T @ b
    axis = np.array(
        [relative[2, 1] - relative[1, 2], relative[0, 2] - relative[2, 0], relative[1, 0] - relative[0, 1]]
    ) / (2.0 * math.sin(angle))
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    step = np.eye(3) + math.sin(max_angle) * k + (1.0 - math.cos(max_angle)) * (k @ k)
    return a @ step


def level_aim(face_aim: np.ndarray) -> np.ndarray:
    """The face aim projected on the horizontal plane at the head's pivot height.

    The daemon knows a direction, not a distance, so the projection is the same
    horizontal direction with the head level: a turn about the vertical only.
    """
    return _rz(yaw_of(face_aim))


def compose(frame: str, face_aim: np.ndarray, app_pose: np.ndarray) -> np.ndarray:
    """The head pose for ``app_pose`` played in ``frame``.

    The app's pose is read relative to the neutral pose (identity), which is how
    the Conversation app's emotions, breathing and gestures are recorded. Its
    position (a lean, a lift) is turned horizontally only, so a pitched aim
    never moves the head up or down.
    """
    pose = np.array(app_pose, dtype=np.float64, copy=True)
    if frame == "absolute":
        return pose
    turn = level_aim(face_aim)
    orientation = face_aim if frame == "centred" else turn
    pose[:3, :3] = orientation @ pose[:3, :3]
    pose[:3, 3] = turn @ pose[:3, 3]
    return pose


def uncompose(frame: str, face_aim: np.ndarray, head_pose: np.ndarray) -> np.ndarray:
    """The app pose that ``compose`` turns into ``head_pose`` (its inverse)."""
    pose = np.array(head_pose, dtype=np.float64, copy=True)
    if frame == "absolute":
        return pose
    turn = level_aim(face_aim)
    orientation = face_aim if frame == "centred" else turn
    pose[:3, :3] = orientation.T @ pose[:3, :3]
    pose[:3, 3] = turn.T @ pose[:3, 3]
    return pose


# --------------------------------------------------------------------- state


class _LayerState:
    """Per-backend state, shared by the control loop and the API thread."""

    def __init__(self, adapter: str) -> None:
        self.lock = threading.Lock()
        self.adapter = adapter
        self.frame = "absolute"
        self.default_frame = "absolute"  # step 4: for commands without a "frame" field
        self.flags = {name: 0 for name in FLAG_COUNTERS}
        self.weights = {name: (1.0 if name == "absolute" else 0.0) for name in FRAMES}
        self.face_aim = np.eye(3)
        self.source = "start"
        self.target_yaw: float | None = None
        self.last_tick: float | None = None
        self.ticks = 0
        self.errors = 0
        self.search_s = SEARCH_S
        self.lease_s = LEASE_S
        self.lease_until: float | None = None
        self.timed_move = False
        self.moving = False
        self.move_end: float | None = None
        self.suspended = False
        self.holding = False

    def snapshot(self) -> tuple[dict[str, float], np.ndarray]:
        with self.lock:
            return dict(self.weights), self.face_aim.copy()

    def force_absolute(self) -> None:
        with self.lock:
            self.frame = "absolute"
            self.default_frame = "absolute"
            self.weights = {name: (1.0 if name == "absolute" else 0.0) for name in FRAMES}
            self.end_moves()

    def end_moves(self) -> None:
        """Cancel the lease and any hold or search (caller holds the lock)."""
        self.lease_until = None
        self.move_end = None
        self.holding = False

    def status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            roll, pitch, yaw = _rpy(self.face_aim)
            return {
                "version": VERSION,
                "daemon_adapter": self.adapter,
                "frame": self.frame,
                "default_frame": self.default_frame,
                "command_fields": dict(self.flags),
                "frame_weights": {k: round(v, 3) for k, v in self.weights.items()},
                "face_aim_deg": {
                    "yaw": round(math.degrees(yaw), 2),
                    "pitch": round(math.degrees(pitch), 2),
                    "roll": round(math.degrees(roll), 2),
                },
                "level_aim_yaw_deg": round(math.degrees(yaw), 2),
                "face_aim_source": self.source,
                "face_target_yaw_deg": None if self.target_yaw is None else round(math.degrees(self.target_yaw), 2),
                "move_in_progress": self.moving,
                "move_reason": (
                    "timed move" if self.timed_move
                    else "lease" if self.moving else None
                ),
                "lease_remaining_s": (
                    None if self.lease_until is None
                    else round(max(0.0, self.lease_until - now), 3)
                ),
                "search_remaining_s": (
                    None if self.moving or self.move_end is None or self.frame == "absolute"
                    else round(max(0.0, self.move_end + self.search_s - now), 3)
                ),
                # Stock's "face lost" timer is kept from expiring (a move, or the
                # search after it): a face lost now is held, not returned.
                "face_loss_timer_paused": self.holding,
                "tracking_stopped_for_move": self.suspended,
                "search_s": self.search_s,
                "lease_s": self.lease_s,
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


def _motors_on(backend: Any) -> bool:
    try:
        mode = backend.get_motor_control_mode()
    except Exception:  # noqa: BLE001 - unknown counts as off: nothing is turned
        return False
    return str(getattr(mode, "value", mode)).lower() == "enabled"


def _relative_weight(weights: dict[str, float]) -> float:
    return weights["centred"] + weights["towards"]


def _target_yaw(backend: Any, adapter: str) -> float | None:
    """Horizontal direction of the stock tracking target (the face as last seen)."""
    if adapter == "rpy":
        rpy = getattr(backend, "_tracking_target_rpy", None)
        return None if rpy is None else float(rpy[2])
    target = getattr(backend, "_tracking_target_pose", None)
    return None if target is None else yaw_of(np.asarray(target))


# ---------------------------------------------------------------------- tick


def _timed_move_running(backend: Any) -> bool:
    try:
        return bool(backend.is_move_running)
    except Exception:  # noqa: BLE001 - unknown counts as no move
        return False


def _before_step(backend: Any, state: _LayerState, now: float) -> bool:
    """Moves, before the stock step (tracking lock held); False = skip the stock step."""
    timed = _timed_move_running(backend)
    with state.lock:
        leased = state.lease_until is not None and now < state.lease_until
        moving = timed or leased
        if state.moving and not moving:
            state.move_end = now
        if moving:
            state.move_end = None
        state.moving, state.timed_move = moving, timed
        frame = state.frame
        search_s = state.search_s
        tracking = bool(getattr(backend, "_tracking_enabled", False)) and float(
            getattr(backend, "_tracking_requested_weight", 0.0)
        ) > 0.0

        if frame == "absolute":
            state.holding = False
            if moving and tracking and _motors_on(backend):
                if not state.suspended:
                    # As if the app had paused tracking: the head plays the move.
                    backend.clear_tracking_aim()
                    state.suspended = True
                return False
            state.suspended = False  # resumes as after a pause
            return True

        state.suspended = False
        if moving:
            floor_end = now
        elif state.move_end is not None and now < state.move_end + search_s:
            floor_end = state.move_end
        else:
            state.holding = False
            return True
        last = getattr(backend, "_last_face_seen", None)
        timeout = float(getattr(backend, "_tracking_lost_timeout", 2.0))
        if last is None or now - last >= timeout:
            state.holding = False  # no face, or already lost: nothing to hold
            return True
        floor = floor_end + search_s - timeout
        state.holding = floor > last
        if floor > last:
            backend._last_face_seen = floor
        return True



def _tick(backend: Any, state: _LayerState, now: float, aim_was_none: bool) -> bool:
    """One control tick after the stock step; True when the head target changed."""
    motors = _motors_on(backend)
    with state.lock:
        dt = 0.0 if state.last_tick is None else min(max(now - state.last_tick, 0.0), MAX_TICK_S)
        state.last_tick = now
        state.ticks += 1
        before_aim = state.face_aim.copy()
        before_weights = dict(state.weights)
        if not motors:
            state.frame = "absolute"
            state.default_frame = "absolute"
            state.weights = {name: (1.0 if name == "absolute" else 0.0) for name in FRAMES}
            state.face_aim = np.eye(3)
            state.source = "motors off"
            state.end_moves()
            state.suspended = False
            return False

        relative = _relative_weight(state.weights) > 0.0 or state.frame != "absolute"
        state.target_yaw = _target_yaw(backend, state.adapter)
        stock = getattr(backend, "_tracking_aim", None)
        if stock is not None and aim_was_none and relative:
            # Stock started a new aim from the measured head, which includes the
            # app's movement in this frame: start it from the held face aim.
            seeded = np.eye(4)
            seeded[:3, :3] = state.face_aim
            backend._tracking_aim = seeded
            if state.adapter == "rpy":
                backend._tracking_aim_rpy = _rpy(state.face_aim)
            stock = seeded
        if stock is not None:
            state.face_aim = np.array(stock, dtype=np.float64)[:3, :3].copy()
            state.source = "tracking"
        elif bool(getattr(backend, "_tracking_enabled", False)):
            state.source = "held"
        else:
            state.face_aim = _slerp_towards(
                state.face_aim, np.eye(3), math.radians(CENTRE_SPEED_DEG_S) * dt
            )
            state.source = "centring"

        step = dt / FRAME_SWITCH_S
        for name in FRAMES:
            goal = 1.0 if name == state.frame else 0.0
            value = state.weights[name]
            state.weights[name] = min(goal, value + step) if value < goal else max(goal, value - step)
        total = sum(state.weights.values())
        if total > 0.0:
            state.weights = {k: v / total for k, v in state.weights.items()}

        moved = not np.allclose(before_aim, state.face_aim, atol=1e-9)
        switched = before_weights != state.weights
        return (moved and _relative_weight(state.weights) > 0.0) or switched


def framed_pose(backend: Any, app_pose: np.ndarray, weights: dict[str, float], face_aim: np.ndarray) -> np.ndarray:
    """The head pose before IK: the stock blend cross-faded with the frames."""
    interp = _ACTIVE["interp"]
    relative = _relative_weight(weights)
    centred = compose("centred", face_aim, app_pose)
    towards = compose("towards", face_aim, app_pose)
    if weights["centred"] <= 0.0:
        framed = towards
    elif weights["towards"] <= 0.0:
        framed = centred
    else:
        framed = interp(towards, centred, weights["centred"] / relative)
    if relative >= 1.0:
        return framed
    stock = np.array(app_pose, dtype=np.float64)
    aim = getattr(backend, "_tracking_aim", None)
    weight = float(getattr(backend, "_tracking_weight", 0.0))
    if aim is not None and weight > 0.0:
        stock = interp(stock, aim, min(max(weight, 0.0), 1.0))
    return interp(stock, framed, relative)


def _go_absolute(backend: Any) -> None:
    """Back to ``absolute`` at once, keeping the head where it is."""
    state = _state_of(backend)
    if state is None:
        return
    weights, face_aim = state.snapshot()
    if _relative_weight(weights) > 0.0:
        app = backend.target_head_pose if backend.target_head_pose is not None else np.eye(4)
        backend.target_head_pose = framed_pose(backend, np.asarray(app, dtype=np.float64), weights, face_aim)
        backend.ik_required = True
    state.force_absolute()


# ------------------------------------------------------------------ wrappers


def _wrap_step(original: Any) -> Any:
    @functools.wraps(original)
    def step_head_tracking(self: Any, *args: Any, **kwargs: Any) -> Any:
        state = _ensure_state(self)
        run_stock = True
        try:
            with self._tracking_lock:
                run_stock = _before_step(self, state, time.monotonic())
        except Exception as exc:  # noqa: BLE001 - never stop the control loop
            state.errors += 1
            if state.errors <= 3:
                logger.exception("aim-frames move check failed: %s", exc)
        aim_was_none = getattr(self, "_tracking_aim", None) is None
        result = original(self, *args, **kwargs) if run_stock else None
        try:
            with self._tracking_lock:
                changed = _tick(self, state, time.monotonic(), aim_was_none)
            if changed:
                self.ik_required = True
        except Exception as exc:  # noqa: BLE001 - never stop the control loop
            state.errors += 1
            if state.errors <= 3:
                logger.exception("aim-frames tick failed: %s", exc)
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
        weights, face_aim = state.snapshot()
        if _relative_weight(weights) <= 0.0:
            return original(self, pose, body_yaw, *args, **kwargs)
        if pose is None:
            pose = self.target_head_pose if self.target_head_pose is not None else np.eye(4)
        head = framed_pose(self, np.asarray(pose, dtype=np.float64), weights, face_aim)
        # The stock face aim must not be blended in on top of the frame. All its
        # writers hold the tracking lock, so the saved weight cannot be lost.
        with self._tracking_lock:
            saved = self._tracking_weight
            self._tracking_weight = 0.0
            try:
                return original(self, head, body_yaw, *args, **kwargs)
            finally:
                self._tracking_weight = saved

    return update_target_head_joints_from_ik


def _wrap_quiesce(original: Any) -> Any:
    @functools.wraps(original)
    def _quiesce_aim_sources(self: Any, *args: Any, **kwargs: Any) -> Any:
        _go_absolute(self)
        return original(self, *args, **kwargs)

    return _quiesce_aim_sources


def _wrap_wake_up(original: Any) -> Any:
    @functools.wraps(original)
    async def wake_up(self: Any, *args: Any, **kwargs: Any) -> Any:
        _go_absolute(self)
        return await original(self, *args, **kwargs)

    return wake_up


def _framed_goto_move(goto_move: type) -> type:
    class FramedGotoMove(goto_move):  # type: ignore[misc, valid-type]
        """A daemon move whose head start is expressed in the app's frame."""

        def __init__(self, *args: Any, **kwargs: Any) -> None:
            state = _ACTIVE.get("state")
            start = kwargs.get("start_head_pose")
            if state is not None and start is not None:
                with state.lock:
                    frame, face_aim = state.frame, state.face_aim.copy()
                if frame != "absolute":
                    # Expressed in the frame the app chose, even while the
                    # cross-fade towards it is still under way: the move then
                    # ends where the frame puts it, and the fade hides the rest.
                    kwargs["start_head_pose"] = uncompose(
                        frame, face_aim, np.asarray(start, dtype=np.float64)
                    )
            super().__init__(*args, **kwargs)

    FramedGotoMove.__name__ = goto_move.__name__
    FramedGotoMove.__qualname__ = goto_move.__qualname__
    setattr(FramedGotoMove, _MARKER, VERSION)
    return FramedGotoMove


# -------------------------------------------------------------------- routes


# ------------------------------------------------------- step 4: command fields


def _has_fields(raw: Any) -> bool:
    """One text search: messages without our fields cost nothing more."""
    if isinstance(raw, str):
        return '"frame"' in raw or '"in_control"' in raw
    if isinstance(raw, (bytes, bytearray)):
        return b'"frame"' in raw or b'"in_control"' in raw
    return False


def _read_fields(raw: Any) -> dict[str, Any]:
    import json

    try:
        obj = json.loads(raw)
    except Exception:  # noqa: BLE001 - Pollen has already accepted it; never fail here
        return {}
    if not isinstance(obj, dict):
        return {}
    return {key: obj[key] for key in ("frame", "in_control") if key in obj}


class _FieldReader:
    """Pollen's message reader, unchanged, plus our two fields read from the raw text.

    Pollen's message formats drop unknown fields, so ``frame`` and ``in_control``
    are taken from the raw message just before Pollen reads it, and kept next to
    the command Pollen built until its processing starts on that same command.
    """

    def __init__(self, inner: Any) -> None:
        self._inner = inner

    def validate_json(self, raw: Any, *args: Any, **kwargs: Any) -> Any:
        message = self._inner.validate_json(raw, *args, **kwargs)
        _PENDING.entry = (message, _read_fields(raw)) if _has_fields(raw) else None
        return message

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)


def _take_fields(message: Any) -> dict[str, Any] | None:
    entry = getattr(_PENDING, "entry", None)
    if entry is None or entry[0] is not message:
        return None
    _PENDING.entry = None
    return entry[1]


def apply_command_fields(backend: Any, kind: str, has_head: bool, fields: dict[str, Any] | None,
                         streamed: bool) -> None:
    """Apply one command's fields before Pollen processes it (see the plan, step 4)."""
    patched = _ACTIVE.get("class")
    if backend is None or patched is None or not isinstance(backend, patched):
        return
    if not fields:
        # Fast path, almost every message: nothing to do unless a head command
        # must bring the frame back to the default.
        if kind not in HEAD_COMMANDS or not has_head:
            return
        state = _state_of(backend)
        if state is None or state.frame == state.default_frame:
            return
    state = _ensure_state(backend)
    fields = fields or {}
    motors = _motors_on(backend)
    # Pollen ignores streamed targets while a timed move runs: ignore their fields too.
    if streamed and _timed_move_running(backend):
        if fields:
            with state.lock:
                state.flags["move_running"] += 1
        return
    with state.lock:
        if "in_control" in fields:
            if fields["in_control"] is not True:
                state.flags["invalid"] += 1
            elif kind not in STREAMED_COMMANDS:
                state.flags["not_applicable"] += 1
            else:
                state.lease_until = time.monotonic() + state.lease_s
                state.flags["in_control"] += 1
        if not (kind in HEAD_COMMANDS and has_head):
            if "frame" in fields:
                state.flags["not_applicable"] += 1
            return
        if "frame" in fields:
            frame = fields["frame"]
            if frame not in FRAMES:
                state.flags["invalid"] += 1
                frame = state.default_frame
            elif frame != "absolute" and not motors:
                state.flags["motors_off"] += 1
                return
            else:
                state.flags["frame_applied"] += 1
        else:
            frame = state.default_frame
            state.flags["back_to_default"] += 1
        if frame != "absolute" and not motors:
            return
        state.frame = frame


def _wrap_process_command(original: Any) -> Any:
    @functools.wraps(original)
    def process_command(self: Any, cmd: Any, *args: Any, **kwargs: Any) -> Any:
        try:
            kind = getattr(cmd, "type", "")
            has_head = getattr(cmd, "head", None) is not None
            apply_command_fields(getattr(self, "backend", None), kind, has_head, _take_fields(cmd),
                                 streamed=kind in STREAMED_COMMANDS)
        except Exception as exc:  # noqa: BLE001 - never block Pollen's command
            logger.warning("aim-frames command fields not applied: %s", exc)
        return original(self, cmd, *args, **kwargs)

    return process_command


def _wrap_task_request(original: Any) -> Any:
    @functools.wraps(original)
    async def _handle_task_request(self: Any, task_req: Any, *args: Any, **kwargs: Any) -> Any:
        try:
            fields = _take_fields(task_req)
            req = getattr(task_req, "req", None)
            if req is not None and hasattr(req, "duration"):  # a goto, not a recorded move
                backend = getattr(self, "backend", None) or getattr(getattr(self, "commands", None), "backend", None)
                apply_command_fields(backend, "goto_target", getattr(req, "head", None) is not None,
                                     fields, streamed=False)
        except Exception as exc:  # noqa: BLE001
            logger.warning("aim-frames task fields not applied: %s", exc)
        return await original(self, task_req, *args, **kwargs)

    return _handle_task_request


def _backend_of(request: Any) -> Any:
    backend = getattr(request.app.state.daemon, "backend", None)
    patched = _ACTIVE.get("class")
    if backend is None or patched is None or not isinstance(backend, patched):
        raise HTTPException(status_code=503, detail="aim-frames is not running")
    return backend


def _add_routes(router: Any) -> None:
    async def status(request: Request) -> dict[str, Any]:
        return _ensure_state(_backend_of(request)).status()

    async def settings(request: Request) -> dict[str, Any]:
        backend = _backend_of(request)
        state = _ensure_state(backend)
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            body = None
        expected = (
            'expected any of {"frame": "absolute" | "centred" | "towards", '
            '"search_s": 0-10, "lease_s": 0.1-5}'
        )
        if not isinstance(body, dict) or not body or not set(body) <= {"frame", *SETTING_RANGES}:
            raise HTTPException(status_code=422, detail=expected)
        if "frame" in body and body["frame"] not in FRAMES:
            raise HTTPException(status_code=422, detail=expected)
        for key, (low, high) in SETTING_RANGES.items():
            if key in body:
                value = body[key]
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                    raise HTTPException(status_code=422, detail=expected)
        if body.get("frame", "absolute") != "absolute" and not _motors_on(backend):
            raise HTTPException(status_code=409, detail="motors are not enabled: wake the robot first")
        with state.lock:
            if "frame" in body:
                state.frame = body["frame"]
                state.default_frame = body["frame"]
            for key in SETTING_RANGES:
                if key in body:
                    setattr(state, key, float(body[key]))
        return state.status()

    async def control(request: Request) -> dict[str, Any]:
        """ "I'm in control": renew the lease (lapses ``lease_s`` after the last call)."""
        backend = _backend_of(request)
        state = _ensure_state(backend)
        with state.lock:
            state.lease_until = time.monotonic() + state.lease_s
        return state.status()

    for path, handler, method in (
        ("/status", status, "GET"),
        ("/settings", settings, "POST"),
        ("/control", control, "POST"),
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
    backend = abstract.Backend
    for name in (
        "_quiesce_aim_sources", "wake_up", "goto_target", "step_head_tracking",
        "is_move_running", "clear_tracking_aim",
    ):
        if not hasattr(backend, name):
            raise RuntimeError(f"stock Backend has no {name}; aim-frames must be reviewed")
    step = inspect.getsource(backend.step_head_tracking)
    ik = inspect.getsource(backend.update_target_head_joints_from_ik)
    goto = inspect.getsource(backend.goto_target)
    for needed, source, what in (
        ("self._tracking_aim", step, "step_head_tracking"),
        ("self._last_face_seen", step, "step_head_tracking"),
        ("self._tracking_lost_timeout", step, "step_head_tracking"),
        ("self._tracking_aim", ik, "update_target_head_joints_from_ik"),
        ("self._tracking_weight", ik, "update_target_head_joints_from_ik"),
        ("start_head_pose=self.get_present_head_pose()", goto, "goto_target"),
    ):
        if needed not in source:
            raise RuntimeError(f"stock {what} changed shape; aim-frames must be reviewed")
    if not np.allclose(np.asarray(backend.INIT_HEAD_POSE), np.eye(4)):
        raise RuntimeError("the neutral head pose is not the identity; aim-frames must be reviewed")
    return "rpy" if "_tracking_aim_rpy" in step else "pose"


def _patch(owner: Any, name: str, replacement: Any) -> None:
    _ORIGINAL[(owner, name)] = owner.__dict__.get(name, _MISSING)
    if callable(replacement) and not isinstance(replacement, type):
        # Keep the wrapped function's attributes: other layers' verifiers read
        # their markers from the outermost wrapper.
        functools.update_wrapper(replacement, getattr(owner, name))
    setattr(replacement, _MARKER, VERSION)
    setattr(owner, name, replacement)


def _check_entry_points(ws_server: Any, commands: Any) -> None:
    """Step 4 reads the raw message on both doors; refuse a daemon where they changed."""
    recv = inspect.getsource(ws_server.WSServer._recv_loop)
    webrtc = inspect.getsource(commands.CommandServer._handle_webrtc_message)
    handle = inspect.getsource(ws_server.WSServer._handle_command)
    for needed, source, what in (
        ("message_adapter.validate_json(raw)", recv, "WSServer._recv_loop"),
        ("self._handle_task_request(msg)", recv, "WSServer._recv_loop"),
        ("process_command(cmd", handle, "WSServer._handle_command"),
        ("command_adapter.validate_json(message)", webrtc, "CommandServer._handle_webrtc_message"),
        ("self.process_command(cmd", webrtc, "CommandServer._handle_webrtc_message"),
    ):
        if needed not in source:
            raise RuntimeError(f"stock {what} changed shape; aim-frames must be reviewed")
    if not hasattr(ws_server.WSServer, "_handle_task_request"):
        raise RuntimeError("stock WSServer has no _handle_task_request; aim-frames must be reviewed")


def _apply_to(backend_class: Any, abstract: Any, interpolation: Any, router: Any | None,
              entry_points: tuple[Any, Any] | None = None) -> None:
    if entry_points is None:
        from reachy_mini.daemon import commands as _commands  # type: ignore[import-untyped]
        from reachy_mini.daemon import ws_server as _ws_server  # type: ignore[import-untyped]

        entry_points = (_ws_server, _commands)
    ws_server, commands = entry_points
    _check_entry_points(ws_server, commands)
    _ADAPTER["name"] = _adapter_for(abstract)
    _ACTIVE["class"] = backend_class
    _ACTIVE["interp"] = interpolation.linear_pose_interpolation
    try:
        _patch(backend_class, "step_head_tracking", _wrap_step(backend_class.step_head_tracking))
        _patch(
            backend_class,
            "update_target_head_joints_from_ik",
            _wrap_ik(backend_class.update_target_head_joints_from_ik),
        )
        _patch(backend_class, "_quiesce_aim_sources", _wrap_quiesce(backend_class._quiesce_aim_sources))
        _patch(backend_class, "wake_up", _wrap_wake_up(backend_class.wake_up))
        _patch(abstract, "GotoMove", _framed_goto_move(abstract.GotoMove))
        _patch(ws_server, "message_adapter", _FieldReader(ws_server.message_adapter))
        _patch(commands, "command_adapter", _FieldReader(commands.command_adapter))
        _patch(commands.CommandServer, "process_command",
               _wrap_process_command(commands.CommandServer.process_command))
        _patch(ws_server.WSServer, "_handle_task_request",
               _wrap_task_request(ws_server.WSServer._handle_task_request))
        if router is not None:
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
    from reachy_mini.utils import interpolation  # type: ignore[import-untyped]

    _apply_to(RobotBackend, abstract, interpolation, sdk_ws.router)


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
