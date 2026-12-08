"""Turn towards the person: the shared core, as pure logic (no robot I/O).

Four parts with small interfaces (owner decision, 2026-12-05), so later
senses and attention choices plug in without reworking this step:

1. Observation sources produce :class:`Observation` (the daemon glue reads the
   camera from the stock tracker; sound can be added later).
2. :class:`PersonEstimate` keeps the best belief of where the person is.
3. :class:`Aim` decides the horizontal direction to face: a tolerance before
   re-aiming, a smooth re-aim, held when the person is lost.
4. Actuation: the head turn (in the daemon glue) and :class:`BodyCentring`,
   which drives the accepted Zone A / Zone B controller with the aim and moves
   a body offset that is added to whatever body angle the app asks for.

All angles are radians in the room (world) frame, 0 = the robot's front,
positive = to the robot's left (counter-clockwise seen from above). Times are
``time.monotonic()`` seconds.
"""

from __future__ import annotations

import dataclasses

import math
from dataclasses import dataclass

from ttp_body_controller import (
    DEFAULT,
    BodyFollowConfig,
    CalmGoto,
    HandoffBodyController,
    ImmediateSetTarget,
    MotionStatus,
    StopMove,
)

DEFAULT_TOLERANCE_DEG = 4.0
"""Owner, 2026-12-05: 6° felt large; 3 or 4. Below about 3° the detector's
1-2° jitter may cause needless re-aims."""

MIN_TOLERANCE_DEG = 1.0
MAX_TOLERANCE_DEG = 20.0

AIM_LIMIT_DEG = 150.0
"""Furthest the aim may turn either way: the I-gain layer's 120° body clamp
plus a head-to-body angle well inside Zone B and the stock 65° limit."""

REAIM_BASE_S = 0.4
REAIM_SPEED_DEG_S = 180.0
"""Re-aim duration = 0.4 s + angle / (180°/s): owner, 2026-12-04, to try."""

RELEASE_S = 1.0
"""Aim back to the front when attention ends (tracking off, sleep)."""

BODY_RELEASE_S = DEFAULT.calm_move_duration_s
"""Body offset back to 0 when following ends: the accepted calm-move timing."""

CAMERA_PRECISION_DEG = 2.0
"""Typical precision of one face sighting (detector jitter is 1-2°)."""


def min_jerk(tau: float) -> float:
    """Minimum-jerk position profile on [0, 1]."""
    if tau <= 0.0:
        return 0.0
    if tau >= 1.0:
        return 1.0
    return tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau))


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class Observation:
    """One sighting of a person's direction by one sense.

    ``azimuth_rad`` is in the room at ``time`` (the moment the sense captured
    it), so the head's own motion is already removed. ``precision_rad`` lets a
    later estimate weigh a face (1-2°) against a voice (tens of degrees).
    """

    source: str
    time: float
    azimuth_rad: float
    precision_rad: float
    elevation_rad: float | None = None
    person_id: str | None = None


class PersonEstimate:
    """Where the person is believed to be.

    Step 1: one person; the latest observation wins and is held when the person
    is lost. Combining sources by precision ("voice at 60°, face at 64°: trust
    the face") belongs here later, without changing the aim or actuation.
    """

    def __init__(self) -> None:
        self._latest: Observation | None = None

    def add(self, observation: Observation) -> None:
        self._latest = observation

    def current(self) -> Observation | None:
        return self._latest

    def clear(self) -> None:
        self._latest = None


class Trajectory:
    """A scalar that moves from one value to another along a min-jerk path."""

    def __init__(self, value: float = 0.0) -> None:
        self.reset(value)

    def reset(self, value: float = 0.0) -> None:
        self._start = value
        self._end = value
        self._t0 = 0.0
        self._duration = 0.0

    def value(self, now: float) -> float:
        if self._duration <= 0.0:
            return self._end
        tau = (now - self._t0) / self._duration
        return self._start + (self._end - self._start) * min_jerk(tau)

    def moving(self, now: float) -> bool:
        return self._duration > 0.0 and now < self._t0 + self._duration

    @property
    def end(self) -> float:
        return self._end

    def go(self, now: float, end: float, duration: float) -> None:
        """Start a move from the current value (restarts any move in progress)."""
        start = self.value(now)
        if duration <= 0.0 or abs(end - start) < 1e-12:
            self.reset(end)
            return
        self._start, self._end, self._t0, self._duration = start, end, now, duration

    def freeze(self, now: float) -> None:
        self.reset(self.value(now))


class Aim:
    """The horizontal direction the robot has decided to face.

    It changes rarely and smoothly: only when the person estimate is more than
    ``tolerance`` away from the committed direction, along a min-jerk re-aim.
    It is held, never erased, when the person is lost or an app pauses.
    """

    def __init__(self, tolerance_rad: float = math.radians(DEFAULT_TOLERANCE_DEG)) -> None:
        self.tolerance_rad = tolerance_rad
        self._trajectory = Trajectory()

    @property
    def target_rad(self) -> float:
        """The committed direction (where the current re-aim ends)."""
        return self._trajectory.end

    def value(self, now: float) -> float:
        return self._trajectory.value(now)

    def moving(self, now: float) -> bool:
        return self._trajectory.moving(now)

    def consider(self, now: float, azimuth_rad: float) -> bool:
        """Re-aim at ``azimuth_rad`` if it is beyond the tolerance. True if so."""
        wanted = clamp(azimuth_rad, math.radians(AIM_LIMIT_DEG))
        if abs(wanted - self.target_rad) <= self.tolerance_rad:
            return False
        travel = abs(wanted - self.value(now))
        duration = REAIM_BASE_S + travel / math.radians(REAIM_SPEED_DEG_S)
        self._trajectory.go(now, wanted, duration)
        return True

    def follow(self, azimuth_rad: float) -> None:
        """Take ``azimuth_rad`` as the direction now, with no tolerance or re-aim.

        Used with stock tracking's own head aim, which is already smoothed and
        eased at the tracking speed (owner, 2026-12-08).
        """
        self._trajectory.reset(clamp(azimuth_rad, math.radians(AIM_LIMIT_DEG)))

    def release(self, now: float) -> None:
        """Ease back to the front (attention ended)."""
        if self.target_rad != 0.0:
            self._trajectory.go(now, 0.0, RELEASE_S)

    def reset(self) -> None:
        self._trajectory.reset(0.0)


class BodyCentring:
    """Centre the body on the aim with the accepted Zone A / Zone B controller.

    The controller is fed the aim where the app fed it the measured head yaw,
    and this offset where it fed the measured body yaw. Its actions move the
    offset: Zone A's calm move is a min-jerk trajectory of the offset (no
    daemon move, so apps keep control), Zone B sets it at once. The daemon glue
    adds the offset to the body angle the app or an animation asks for, so
    animations play around the aim and finish aligned with it.
    """

    def __init__(self, config: BodyFollowConfig = DEFAULT) -> None:
        self.config = config
        self.controller = HandoffBodyController(config)
        self._offset = Trajectory()
        self._calm_active = False
        self._calm_completed = False
        self._following = False
        self.last_sample: dict | None = None

    def offset(self, now: float) -> float:
        return self._offset.value(now)

    @property
    def delay_s(self) -> float:
        """How long the head must stay to one side before the calm body turn."""
        return self.config.observation_window_s * self.config.observation_windows_required

    def set_delay_s(self, delay_s: float) -> None:
        """Change that delay live (the observation windows are rescaled)."""
        config = dataclasses.replace(
            self.config,
            observation_window_s=delay_s / self.config.observation_windows_required,
        )
        self.config = config
        self.controller.config = config
        self.controller._observer.cfg = config
        self.controller._observer.clear()

    @property
    def following(self) -> bool:
        return self._following

    def step(self, now: float, aim_rad: float) -> float:
        """One control tick while following. Returns the offset to apply."""
        if not self._following:
            self.controller.reset()
            self._following = True
            self._calm_active = self._calm_completed = False
            self._offset.freeze(now)  # a release in progress stops where it is
        status = self._motion_status(now)
        out = self.controller.update(
            now=now,
            head_world_yaw_rad=aim_rad,
            body_yaw_rad=self._offset.value(now),
            body_motion_active=False,
            last_motion_status=status,
        )
        for action in out.actions:
            if isinstance(action, CalmGoto):
                self._offset.go(now, action.body_yaw_target_rad, action.duration_s)
                self._calm_active, self._calm_completed = True, False
            elif isinstance(action, ImmediateSetTarget):
                self._offset.reset(action.body_yaw_target_rad)
                self._calm_active = self._calm_completed = False
            elif isinstance(action, StopMove):
                self._offset.freeze(now)
                self._calm_active, self._calm_completed = False, True
        self.last_sample = out.sample
        return self._offset.value(now)

    def _motion_status(self, now: float) -> MotionStatus | None:
        if self._calm_active:
            if self._offset.moving(now):
                return MotionStatus.ACTIVE
            self._calm_active, self._calm_completed = False, True
        if self._calm_completed:
            self._calm_completed = False
            return MotionStatus.COMPLETED
        return None

    def release(self, now: float) -> float:
        """Following ended: ease the offset back to 0. Returns the offset."""
        if self._following:
            self._following = False
            self.controller.reset()
            self._calm_active = self._calm_completed = False
            self._offset.go(now, 0.0, BODY_RELEASE_S)
        return self._offset.value(now)

    def reset(self) -> None:
        """Instant 0 (motors off: nothing moves)."""
        self._following = False
        self.controller.reset()
        self._offset.reset(0.0)
        self._calm_active = self._calm_completed = False
