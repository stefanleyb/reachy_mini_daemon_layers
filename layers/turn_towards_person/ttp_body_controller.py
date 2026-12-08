"""The accepted two-zone body controller (Zone A / Zone B), unchanged.

Copied verbatim from the body-following app (`apps/reachy_mini_body_following`,
commit df84d12): `config.py` then `controller.py`, joined into one module so the
layer has no package import. Owner decision, 2026-12-05: keep this controller
and its parameters exactly as implemented and accepted. The layer feeds it the
aim (instead of the measured head yaw) and its own body offset (instead of the
measured body yaw), and executes its actions on that offset.

Do not edit the logic here: change it in the app, test it there, and copy it
again.
"""

from __future__ import annotations

# ---- config.py ----

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class BodyFollowConfig:
    control_hz: float = 50.0

    yaw_centre_offset_deg: float = 0.0
    """Measured head-relative yaw treated as visually centred.

    Was -5.0, with no recorded rationale anywhere in the code, the run notes or
    the plan. It is NOT a camera correction: the camera extrinsics put the lens
    laterally centred in the head (`DEFAULT_HEAD_TO_CAMERA_TRANSFORM` translation
    y = 0), so there is no optical reason for a yaw bias.

    The arithmetic it produced: A's target is
    ``mean_head_world - yaw_centre_offset``, so -5 deg commanded the body 5 deg
    PAST the head, leaving head-relative yaw at -5 deg on a perfectly executed
    move. Measured across the 2026-09-14 session: median head_rel -3.81 deg,
    consistently past the head, which the operator saw directly.

    The likely origin is compensation for the servo undershoot: with
    ``position_i_gain = 0`` the body fell 2-8 deg short, so pushing the target
    further partly cancelled it. With an integrator the body now delivers what it
    is asked, so the offset double-counts. Set to 0 so the body aims at the head.

    If 0 turns out to look wrong, the offset is real and belongs here with a
    reason — not as an unexplained constant."""

    zone_a_deg: float = 15.0
    """A window qualifies when its mean corrected separation exceeds this."""

    zone_b_deg: float = 40.0
    """Immediate B relief is eligible above this measured separation."""

    b_relief_margin_deg: float = 2.0
    """B aims inside its boundary: 40° entry minus 2° gives 38° residual."""

    observation_window_s: float = 0.5
    observation_windows_required: int = 2
    calm_move_duration_s: float = 1.5
    motion_timeout_grace_s: float = 1.0
    """Safety grace beyond an A move's duration, also used while stopping it."""

    meaningful_change_deg: float = 1.0
    """Shared resolution for measured body movement, B target resends, and
    stale-trajectory direction checks."""

    b_update_max_hz: float = 20.0

    a_returning_margin_deg: float = 3.0
    """Zone A waits while the head is already coming back towards the body:
    the separation now is this much smaller than over the last window (owner,
    2026-12-08: a quick visit to one side and back turned the body the wrong
    way)."""

    @property
    def dt(self) -> float:
        return 1.0 / self.control_hz

    @property
    def yaw_centre_offset_rad(self) -> float:
        return math.radians(self.yaw_centre_offset_deg)

    @property
    def zone_a_rad(self) -> float:
        return math.radians(self.zone_a_deg)

    @property
    def zone_b_rad(self) -> float:
        return math.radians(self.zone_b_deg)

    @property
    def b_relief_margin_rad(self) -> float:
        return math.radians(self.b_relief_margin_deg)

    @property
    def b_relief_target_rad(self) -> float:
        return self.zone_b_rad - self.b_relief_margin_rad

    @property
    def meaningful_change_rad(self) -> float:
        return math.radians(self.meaningful_change_deg)

    @property
    def b_min_update_interval_s(self) -> float:
        return 1.0 / self.b_update_max_hz

    @property
    def calm_move_timeout_s(self) -> float:
        return self.calm_move_duration_s + self.motion_timeout_grace_s


DEFAULT = BodyFollowConfig()


# ---- controller.py ----

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any


_DEG = 180.0 / math.pi
_EPS_RAD = 1e-9


class MotionStatus(str, Enum):
    IDLE = "idle"
    ACTIVE = "active"
    INTERRUPTED = "interrupted"
    COMPLETED = "completed"
    FAILED = "failed"


@dataclass(frozen=True)
class CalmGoto:
    body_yaw_target_rad: float
    duration_s: float
    kind: str = "calm_goto"


@dataclass(frozen=True)
class ImmediateSetTarget:
    body_yaw_target_rad: float
    kind: str = "immediate_set_target"


@dataclass(frozen=True)
class StopMove:
    kind: str = "stop_move"


Action = CalmGoto | ImmediateSetTarget | StopMove


class State(str, Enum):
    INACTIVE = "inactive"
    OBSERVING = "observing"
    IMMEDIATE_B = "immediate_b"
    CALM_MOVE_A = "calm_move_a"
    STOPPING_STALE_A = "stopping_stale_a"
    SAFETY_STOPPED = "safety_stopped"
    ABORTED = "aborted"


@dataclass
class ControllerOutput:
    actions: list[Action]
    state: State
    stop_reason: str | None
    sample: dict[str, Any]


@dataclass
class MeasuredWindow:
    """One non-overlapping observation window."""

    started_at: float
    ended_at: float
    sum_e: float
    sum_head_world: float
    n: int
    body_min: float
    body_max: float

    @classmethod
    def first(cls, now: float, e: float, head_world: float,
              body: float) -> "MeasuredWindow":
        return cls(now, now, e, head_world, 1, body, body)

    def add(self, now: float, e: float, head_world: float, body: float) -> None:
        self.ended_at = now
        self.sum_e += e
        self.sum_head_world += head_world
        self.n += 1
        self.body_min = min(self.body_min, body)
        self.body_max = max(self.body_max, body)

    @property
    def mean_e(self) -> float:
        return self.sum_e / self.n

    @property
    def mean_head_world(self) -> float:
        return self.sum_head_world / self.n

    @property
    def body_range(self) -> float:
        return self.body_max - self.body_min


class ContinuousAObserver:
    """Build A evidence from contiguous, measured-body-stationary windows.

    This is the only barycentre implementation. B does not duplicate it and no
    B-to-A handoff exists. A is ready only when the latest required windows are
    beyond A on the same side and the measured body range across their combined
    interval does not exceed the shared meaningful-change threshold.
    """

    def __init__(self, cfg: BodyFollowConfig) -> None:
        self.cfg = cfg
        self.clear()

    def clear(self) -> None:
        self._current: MeasuredWindow | None = None
        self._completed: list[MeasuredWindow] = []

    @property
    def completed(self) -> list[MeasuredWindow]:
        return list(self._completed)

    def add(self, now: float, e: float, head_world: float, body: float) -> None:
        if self._current is None:
            self._current = MeasuredWindow.first(now, e, head_world, body)
            return

        self._current.add(now, e, head_world, body)
        if self._current.body_range > self.cfg.meaningful_change_rad + _EPS_RAD:
            self._completed = []
            self._current = MeasuredWindow.first(now, e, head_world, body)
            return

        if now - self._current.started_at + _EPS_RAD < self.cfg.observation_window_s:
            return

        self._completed.append(self._current)
        keep = self.cfg.observation_windows_required
        if len(self._completed) > keep:
            self._completed = self._completed[-keep:]
        self._current = None

    def ready_window(self) -> MeasuredWindow | None:
        need = self.cfg.observation_windows_required
        if len(self._completed) < need:
            return None
        windows = self._completed[-need:]
        a = self.cfg.zone_a_rad
        same_side = (all(w.mean_e > a for w in windows)
                     or all(w.mean_e < -a for w in windows))
        if not same_side:
            return None
        if self.combined_body_range() > self.cfg.meaningful_change_rad + _EPS_RAD:
            return None
        return windows[-1]

    def combined_body_range(self) -> float:
        windows = self._completed[-self.cfg.observation_windows_required:]
        if not windows:
            return 0.0
        return max(w.body_max for w in windows) - min(w.body_min for w in windows)


def _sign(value: float) -> float:
    return 1.0 if value >= 0.0 else -1.0


@dataclass
class HandoffBodyController:
    config: BodyFollowConfig = field(default_factory=lambda: DEFAULT)

    def __post_init__(self) -> None:
        self._observer = ContinuousAObserver(self.config)
        self.reset()

    def reset(self) -> None:
        self._state = State.INACTIVE
        self._stop_reason: str | None = None
        self._abort_reason: str | None = None
        self._observer.clear()
        self._a_target_rad: float | None = None
        self._a_motion_confirmed = False
        self._a_started_at: float | None = None
        self._a_stop_requested_at: float | None = None
        self._b_last_cmd_rad: float | None = None
        self._b_last_cmd_t: float | None = None
        self._b_outstanding_target_rad: float | None = None

    def abort(self, reason: str) -> None:
        self._abort_reason = reason

    @property
    def state(self) -> State:
        return self._state

    def update(
        self,
        now: float,
        head_world_yaw_rad: float,
        body_yaw_rad: float,
        body_motion_active: bool,
        last_motion_status: MotionStatus | None = None,
    ) -> ControllerOutput:
        cfg = self.config
        e = head_world_yaw_rad - body_yaw_rad - cfg.yaw_centre_offset_rad
        actions: list[Action] = []

        if self._state in (State.ABORTED, State.SAFETY_STOPPED):
            return self._emit(now, e, head_world_yaw_rad, body_yaw_rad, actions)
        if self._abort_reason is not None:
            if last_motion_status == MotionStatus.ACTIVE:
                actions.append(StopMove())
            self._state = State.ABORTED
            self._stop_reason = self._abort_reason
            self._clear_a_motion_state()
            self._clear_b_command_state()
            return self._emit(now, e, head_world_yaw_rad, body_yaw_rad, actions)
        if last_motion_status == MotionStatus.FAILED:
            self._enter_safety("motion_task_failed")
            return self._emit(now, e, head_world_yaw_rad, body_yaw_rad, actions)
        if self._state == State.INACTIVE:
            self._state = State.OBSERVING

        goto_active = last_motion_status == MotionStatus.ACTIVE
        if self._state == State.CALM_MOVE_A:
            self._handle_active_a(
                now, e, body_yaw_rad, goto_active, last_motion_status, actions)
        elif self._state == State.STOPPING_STALE_A:
            self._handle_stopping_a(
                now, e, head_world_yaw_rad, body_yaw_rad, goto_active, actions)
        else:
            self._arbitrate(now, e, head_world_yaw_rad, body_yaw_rad,
                            body_motion_active, actions)

        return self._emit(now, e, head_world_yaw_rad, body_yaw_rad, actions)

    def _arbitrate(self, now: float, e: float, head_world: float, body: float,
                   body_motion_active: bool, actions: list[Action]) -> None:
        # A daemon-managed body task is not stationary evidence. B set_target
        # movement is intentionally judged from measured body yaw instead.
        if body_motion_active:
            self._observer.clear()
        else:
            self._observer.add(now, e, head_world, body)

        ready = self._observer.ready_window()
        if ready is not None and abs(e) < abs(ready.mean_e) - math.radians(
            self.config.a_returning_margin_deg
        ):
            ready = None  # the head is coming back: keep observing
        if ready is not None:
            target = ready.mean_head_world - self.config.yaw_centre_offset_rad
            actions.append(CalmGoto(target, self.config.calm_move_duration_s))
            self._observer.clear()
            self._a_target_rad = target
            self._a_motion_confirmed = False
            self._a_started_at = now
            self._a_stop_requested_at = None
            self._clear_b_command_state()
            self._state = State.CALM_MOVE_A
            return

        if abs(e) > self.config.zone_b_rad:
            target = self._b_target(e, body)
            if self._b_should_send(now, target):
                actions.append(ImmediateSetTarget(target))
                self._b_last_cmd_rad = target
                self._b_last_cmd_t = now
                self._b_outstanding_target_rad = target
            self._state = State.IMMEDIATE_B
            return

        # Below B, keep the last direct target so the actuator can finish toward
        # 38°. Cancel it only if new head motion makes it counterproductive.
        outstanding = self._b_outstanding_target_rad
        if outstanding is not None:
            if self._target_reached(outstanding, body):
                self._clear_b_command_state()
            elif self._direction_is_counterproductive(outstanding, body, e):
                actions.append(ImmediateSetTarget(body))
                self._clear_b_command_state()
        self._state = State.OBSERVING

    def _handle_active_a(self, now: float, e: float, body: float, goto_active: bool,
                         status: MotionStatus | None,
                         actions: list[Action]) -> None:
        if goto_active:
            self._a_motion_confirmed = True

        # Completion wins over directional reassessment: there is no live
        # trajectory left to stop once the daemon reports it completed.
        if status == MotionStatus.COMPLETED or (
                self._a_motion_confirmed and not goto_active):
            self._clear_a_motion_state()
            self._observer.clear()
            self._state = State.OBSERVING
            return

        if (self._a_started_at is not None
                and now - self._a_started_at
                > self.config.calm_move_timeout_s + _EPS_RAD):
            actions.append(StopMove())
            self._enter_safety("a_motion_timeout")
            return

        if self._a_target_rad is not None and self._direction_is_counterproductive(
                self._a_target_rad, body, e):
            actions.append(StopMove())
            self._observer.clear()
            self._a_stop_requested_at = now
            self._state = State.STOPPING_STALE_A

    def _handle_stopping_a(self, now: float, e: float, head_world: float,
                           body: float, goto_active: bool,
                           actions: list[Action]) -> None:
        if goto_active:
            if (self._a_stop_requested_at is not None
                    and now - self._a_stop_requested_at
                    > self.config.motion_timeout_grace_s + _EPS_RAD):
                actions.append(StopMove())
                self._enter_safety("a_stop_timeout")
            return
        self._clear_a_motion_state()
        self._observer.clear()
        self._state = State.OBSERVING
        self._arbitrate(now, e, head_world, body, False, actions)

    def _b_target(self, e: float, body: float) -> float:
        return body + _sign(e) * (
            abs(e) - self.config.b_relief_target_rad)

    def _b_should_send(self, now: float, target: float) -> bool:
        if self._b_last_cmd_rad is None or self._b_last_cmd_t is None:
            return True
        changed = abs(target - self._b_last_cmd_rad) >= (
            self.config.meaningful_change_rad - _EPS_RAD)
        cadence_ok = now - self._b_last_cmd_t >= (
            self.config.b_min_update_interval_s - _EPS_RAD)
        return changed and cadence_ok

    def _target_reached(self, target: float, body: float) -> bool:
        return abs(target - body) <= self.config.meaningful_change_rad + _EPS_RAD

    def _direction_is_counterproductive(self, target: float, body: float,
                                         e: float) -> bool:
        remaining = target - body
        threshold = self.config.meaningful_change_rad
        return (abs(remaining) >= threshold - _EPS_RAD
                and abs(e) >= threshold - _EPS_RAD
                and remaining * e < 0.0)

    def _clear_b_command_state(self) -> None:
        self._b_last_cmd_rad = None
        self._b_last_cmd_t = None
        self._b_outstanding_target_rad = None

    def _clear_a_motion_state(self) -> None:
        self._a_target_rad = None
        self._a_motion_confirmed = False
        self._a_started_at = None
        self._a_stop_requested_at = None

    def _enter_safety(self, reason: str) -> None:
        self._state = State.SAFETY_STOPPED
        self._stop_reason = reason
        self._observer.clear()
        self._clear_a_motion_state()
        self._clear_b_command_state()

    def _emit(self, now: float, e: float, head_world: float, body: float,
              actions: list[Action]) -> ControllerOutput:
        windows = self._observer.completed
        ready = self._observer.ready_window()
        sample = {
            "t": now,
            "state": self._state.value,
            "e_deg": round(e * _DEG, 2),
            "head_world_yaw_deg": round(head_world * _DEG, 2),
            "body_yaw_deg": round(body * _DEG, 2),
            "a_window_means_deg": [round(w.mean_e * _DEG, 2) for w in windows],
            "a_window_body_ranges_deg": [
                round(w.body_range * _DEG, 3) for w in windows],
            "a_combined_body_range_deg": round(
                self._observer.combined_body_range() * _DEG, 3),
            "a_window_count": len(windows),
            "a_ready": ready is not None,
            "a_target_deg": (None if self._a_target_rad is None
                             else round(self._a_target_rad * _DEG, 2)),
            "b_last_cmd_deg": (None if self._b_last_cmd_rad is None
                               else round(self._b_last_cmd_rad * _DEG, 2)),
            "b_outstanding_target_deg": (
                None if self._b_outstanding_target_rad is None
                else round(self._b_outstanding_target_rad * _DEG, 2)),
            "actions": [action.kind for action in actions],
            "stop_reason": self._stop_reason,
        }
        return ControllerOutput(actions, self._state, self._stop_reason, sample)
