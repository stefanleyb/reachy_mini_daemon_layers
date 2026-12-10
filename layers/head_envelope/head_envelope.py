"""head-envelope: every head position the daemon plays stays inside what the robot can reach.

The zone is Pollen's own: a position is reachable when the daemon's analytical
kinematics gives an answer and the six head motors stay within the stops in
Pollen's ``hardware_config.yaml`` (the limits flashed into the motors; the
simulator model uses the same numbers, checked at start).

The wrapper sits on ``AnalyticalKinematics.ik``: every head position goes through
it already composed (move, face-tracking blend, aim-frames, speech wobble), just
before the motors, on the robot and in the simulator.

* Fast path: stock computes the motor angles; the layer only checks them against
  the stops. Result identical to stock.
* Out of reach (owner rule 2026-12-10, as Placo did when Pollen made the
  emotions): the closest reachable position, giving up first the head's offsets
  (height, forward/back, sideways), then the tilt (in the same direction), then
  the turn towards the body, each by halving. If nothing works, the stock result
  is returned unchanged (IK error, head holds its position).
* Fast, approximate on purpose (owner, 2026-12-10): a position out of reach was
  never meant to exist (it lies outside the space where movements take place), so
  there is no perfect answer to look for. The search starts from the previous
  frame's answer, stops at 1/256 of the distance, and after a time limit (1 ms by
  default, ``POST .../settings {"time_limit_ms": ...}``) plays the best reachable
  position found so far. It is always reachable: every kept candidate has passed
  the check.

No soft band (owner, 2026-12-10: simple first). Plan and cases: ``PLAN.md``.
"""

from __future__ import annotations

import functools
import inspect
import logging
import math
import re
import threading
import time
from importlib.resources import files
from typing import Any

import numpy as np
from fastapi import HTTPException, Request

VERSION = "2026-12-10.3"
_MARKER = "__head_envelope__"
ROUTE_PREFIX = "/api/layers/head-envelope"
PRECISION = 1.0 / 256.0  # the search stops when the answer is known to this fraction of the
#                         distance: the coarsest that keeps the old smoothness (worst motor step
#                         0.91 degree in case 10, as with 1/1024; 1/128 gives 1.11, 1/64 gives 2.39)
HINT_WINDOW = 1.0 / 64.0  # around the previous answer, tested first
HINT_MAX_AGE_S = 0.2  # a previous answer older than this is not used
TIME_LIMIT_S = 0.001  # after this, return the best reachable position found so far: a live
#                       calculation gets a time limit, and an out-of-reach position has no
#                       perfect answer anyway (owner). Configurable: POST .../settings.
DEFAULT_TIME_LIMIT_S = TIME_LIMIT_S
TIME_LIMIT_RANGE_MS = (0.1, 20.0)  # up to one control-loop period (50 Hz)
RANGE_TOLERANCE_RAD = math.radians(0.5)  # config vs simulator model
LOG_EVERY_S = 5.0
STEPS = ("offsets", "tilt", "turn")

logger = logging.getLogger(__name__)

_ORIGINAL: dict[str, Any] = {}
_ROUTERS: list[Any] = []
_LOCK = threading.Lock()
# Stop angles, set by apply(): (6,) arrays in radians, IK joint order stewart_1..6.
_LOW: np.ndarray = np.full(6, -np.inf)
_HIGH: np.ndarray = np.full(6, np.inf)
_RANGES: dict[str, Any] = {}


def _new_stats() -> dict[str, Any]:
    return {
        "cut_short": 0,
        "solves": 0,
        "calls": 0,
        "corrected": 0,
        "by_step": {name: 0 for name in STEPS},
        "unresolved": 0,
        "last": None,
        "correction_us_max": 0.0,
        "correction_us_total": 0.0,
        "correction_cpu_us_max": 0.0,
        "correction_cpu_us_total": 0.0,
        "last_log": -math.inf,
    }


_STATS = _new_stats()
_HINTS: dict[str, tuple[float, float]] = {}  # step -> (kept fraction, monotonic time)


# ------------------------------------------------------------------ geometry


def _rodrigues(vector: np.ndarray) -> np.ndarray:
    angle = math.sqrt(float(vector @ vector))
    if angle < 1e-12:
        return np.eye(3)
    k = vector / angle
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * kx + (1.0 - math.cos(angle)) * (kx @ kx)


def _log_map(rotation: np.ndarray) -> np.ndarray:
    """Rotation vector of a 3x3 rotation (angle < 180 deg for a tilt)."""
    cos_angle = max(-1.0, min(1.0, (float(np.trace(rotation)) - 1.0) / 2.0))
    angle = math.acos(cos_angle)
    if angle < 1e-12:
        return np.zeros(3)
    axis = np.array([
        rotation[2, 1] - rotation[1, 2],
        rotation[0, 2] - rotation[2, 0],
        rotation[1, 0] - rotation[0, 1],
    ])
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12:  # 180 deg: not a tilt the robot can be asked to keep
        return np.zeros(3)
    return axis / norm * angle


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def turn_of(rotation: np.ndarray) -> float:
    """Turn about the vertical (swing-twist: rotation = Rz(turn) @ tilt)."""
    return math.atan2(rotation[1, 0] - rotation[0, 1], rotation[0, 0] + rotation[1, 1])


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _describe(pose: np.ndarray) -> dict[str, float]:
    rotation = pose[:3, :3]
    turn = turn_of(rotation)
    tilt = _log_map(_rz(-turn) @ rotation)
    return {
        "x_mm": round(float(pose[0, 3]) * 1000.0, 2),
        "y_mm": round(float(pose[1, 3]) * 1000.0, 2),
        "z_mm": round(float(pose[2, 3]) * 1000.0, 2),
        "tilt_deg": round(math.degrees(float(np.linalg.norm(tilt))), 2),
        "turn_deg": round(math.degrees(turn), 2),
    }


# -------------------------------------------------------------------- search


def _make_check(low: np.ndarray, high: np.ndarray) -> Any:
    """The fast-path check, unrolled on plain floats: about 0.4 us against 5 us with numpy.

    Any comparison with NaN is False, so "no answer" from the kinematics is out of reach.
    """
    l1, l2, l3, l4, l5, l6 = (float(v) for v in low)
    h1, h2, h3, h4, h5, h6 = (float(v) for v in high)

    def check(joints: Any) -> bool:
        try:
            _, v1, v2, v3, v4, v5, v6 = joints.tolist()
        except Exception:  # noqa: BLE001 - not a 7-value array
            try:
                _, v1, v2, v3, v4, v5, v6 = (float(v) for v in joints)
            except Exception:  # noqa: BLE001
                return False
        return (l1 <= v1 <= h1 and l2 <= v2 <= h2 and l3 <= v3 <= h3
                and l4 <= v4 <= h4 and l5 <= v5 <= h5 and l6 <= v6 <= h6)

    return check


_check = _make_check(_LOW, _HIGH)


def reachable(joints: Any) -> bool:
    """Stock answered (no NaN) and the six head motors are within their stops."""
    return _check(joints)


def _furthest(make: Any, solve: Any, step: str = "", deadline: float = math.inf,
              tried: list[int] | None = None) -> tuple[float, Any] | None:
    """Largest s in [0, 1) with make(s) reachable, to within PRECISION, given make(1) is not.

    None if make(0) is not reachable. Starts from this step's previous answer when it is
    recent; after the deadline, returns the best reachable s found so far (every kept
    candidate has passed the reachability check).
    """
    def test(fraction: float) -> Any:
        if tried is not None:
            tried[0] += 1
        candidate = solve(make(fraction))
        return candidate if reachable(candidate) else None

    low, high, best = None, 1.0, None
    hint = _HINTS.get(step)
    if hint is not None and time.monotonic() - hint[1] <= HINT_MAX_AGE_S:
        guess = hint[0]
        found = test(guess)
        if found is not None:
            low, best = guess, found
            above = guess + HINT_WINDOW
            if above < 1.0:
                found = test(above)
                if found is not None:
                    low, best = above, found
                else:
                    high = above
        else:
            high = guess
            below = guess - HINT_WINDOW
            if below > 0.0:
                found = test(below)
                if found is not None:
                    low, best = below, found
                else:
                    high = below
    if low is None:
        found = test(0.0)
        if found is None:
            return None
        low, best = 0.0, found
    while high - low > PRECISION:
        if time.perf_counter() > deadline:
            _STATS["cut_short"] += 1
            break
        middle = (low + high) / 2.0
        found = test(middle)
        if found is not None:
            low, best = middle, found
        else:
            high = middle
    _HINTS[step] = (low, time.monotonic())
    return low, best


def closest_reachable(pose: np.ndarray, solve: Any, automatic_turn: bool, body_yaw: float,
                      deadline: float = math.inf, tried: list[int] | None = None,
                      ) -> tuple[str, float, Any, np.ndarray] | None:
    """(step, kept fraction, joints, played pose) along the agreed order, or None."""
    rotation = pose[:3, :3]
    offsets = pose[:3, 3].copy()

    def with_offsets(s: float) -> np.ndarray:
        candidate = pose.copy()
        candidate[:3, 3] = offsets * s
        return candidate

    if float(offsets @ offsets) > 0.0:
        found = _furthest(with_offsets, solve, "offsets", deadline, tried)
        if found is not None:
            return "offsets", found[0], found[1], with_offsets(found[0])

    turn = turn_of(rotation)
    upright = _rz(turn)
    tilt = _log_map(upright.T @ rotation)

    def with_tilt(s: float) -> np.ndarray:
        candidate = np.eye(4)
        candidate[:3, :3] = upright @ _rodrigues(tilt * s)
        return candidate

    found = _furthest(with_tilt, solve, "tilt", deadline, tried)
    if found is not None:
        return "tilt", found[0], found[1], with_tilt(found[0])

    # In practice only when the body does not follow the head (automatic turn
    # off): bring the turn towards the body's requested angle.
    del automatic_turn  # kept in the signature for the status and the tests
    towards = body_yaw
    difference = _wrap(turn - towards)

    def with_turn(s: float) -> np.ndarray:
        candidate = np.eye(4)
        candidate[:3, :3] = _rz(towards + difference * s)
        return candidate

    found = _furthest(with_turn, solve, "turn", deadline, tried)
    if found is not None:
        return "turn", found[0], found[1], with_turn(found[0])
    return None


# ------------------------------------------------------------------- wrapper


def _wrap_ik(original: Any) -> Any:
    @functools.wraps(original)
    def ik(self: Any, pose: Any, body_yaw: float = 0.0, *args: Any, **kwargs: Any) -> Any:
        joints = original(self, pose, body_yaw, *args, **kwargs)
        stats = _STATS
        stats["calls"] += 1
        if _check(joints):
            return joints
        started = time.perf_counter()
        started_cpu = time.thread_time()
        request = np.asarray(pose, dtype=np.float64)

        def solve(candidate: np.ndarray) -> Any:
            return original(self, candidate, body_yaw, *args, **kwargs)

        tried = [0]
        try:
            found = closest_reachable(
                request, solve, bool(getattr(self, "automatic_body_yaw", True)), float(body_yaw or 0.0),
                deadline=started + TIME_LIMIT_S, tried=tried,
            )
        except Exception as exc:  # noqa: BLE001 - never worse than stock
            logger.warning("head-envelope search failed: %s", exc)
            found = None
        spent_us = (time.perf_counter() - started) * 1e6
        cpu_us = (time.thread_time() - started_cpu) * 1e6
        with _LOCK:
            stats["correction_us_max"] = max(stats["correction_us_max"], spent_us)
            stats["correction_us_total"] += spent_us
            stats["correction_cpu_us_max"] = max(stats["correction_cpu_us_max"], cpu_us)
            stats["correction_cpu_us_total"] += cpu_us
            stats["solves"] += tried[0]
            if found is None:
                stats["unresolved"] += 1
                return joints
            step, kept, result, played = found
            stats["corrected"] += 1
            stats["by_step"][step] += 1
            now = time.monotonic()
            stats["last"] = {
                "at": now,
                "step": step,
                "kept_fraction": round(kept, 4),
                "requested": request,  # described when the status is read
                "played": played,
                "us": round(spent_us, 1),
                "cpu_us": round(cpu_us, 1),
            }
            if now - stats["last_log"] >= LOG_EVERY_S:
                stats["last_log"] = now
                logger.info(
                    "head-envelope: position out of reach, played the closest one "
                    "(%s reduced, %.0f%% kept); %d corrections so far",
                    step, kept * 100.0, stats["corrected"],
                )
        return result

    return ik


# -------------------------------------------------------------------- ranges


def _radians_from_raw(raw: int) -> float:
    return (int(raw) - 2048) * 2.0 * math.pi / 4096.0


def load_ranges(config_path: str, model_path: str | None) -> dict[str, Any]:
    """Stops from Pollen's hardware config, cross-checked with the simulator model."""
    import yaml

    with open(config_path) as fh:
        config = yaml.safe_load(fh)
    motors: dict[str, Any] = {}
    for entry in config["motors"]:
        motors.update(entry)
    low, high = [], []
    for index in range(1, 7):
        params = motors[f"stewart_{index}"]
        low.append(_radians_from_raw(params["lower_limit"]))
        high.append(_radians_from_raw(params["upper_limit"]))
    checked = False
    if model_path is not None:
        with open(model_path) as fh:
            model = fh.read()
        for index in range(1, 7):
            match = re.search(
                rf'name="stewart_{index}" type="hinge" range="([-\d.eE+]+) ([-\d.eE+]+)"', model
            )
            if match is None:
                raise RuntimeError(f"simulator model has no range for stewart_{index}")
            model_low, model_high = float(match.group(1)), float(match.group(2))
            if (abs(model_low - low[index - 1]) > RANGE_TOLERANCE_RAD
                    or abs(model_high - high[index - 1]) > RANGE_TOLERANCE_RAD):
                raise RuntimeError(
                    f"stewart_{index}: config and simulator model disagree; head-envelope must be reviewed"
                )
        checked = True
    return {"low": np.array(low), "high": np.array(high), "checked_against_model": checked}


def _package_paths() -> tuple[str, str | None]:
    import reachy_mini  # type: ignore[import-untyped]

    root = files(reachy_mini)
    config = str(root.joinpath("assets/config/hardware_config.yaml"))
    model = root.joinpath("descriptions/reachy_mini/mjcf/reachy_mini.xml")
    return config, (str(model) if model.is_file() else None)


# ---------------------------------------------------------------- status route


def status() -> dict[str, Any]:
    with _LOCK:
        stats = {key: value for key, value in _STATS.items() if key != "last_log"}
        stats["by_step"] = dict(_STATS["by_step"])
        last = dict(_STATS["last"]) if _STATS["last"] else None
    if last is not None:
        last["age_s"] = round(time.monotonic() - last.pop("at"), 2)
        last["requested"] = _describe(last["requested"])
        last["played"] = _describe(last["played"])
    corrected = stats["corrected"] + stats["unresolved"]
    return {
        "version": VERSION,
        "applied": is_applied(),
        "stops_deg": [
            [round(math.degrees(a), 1), round(math.degrees(b), 1)] for a, b in zip(_LOW, _HIGH)
        ],
        "stops_checked_against_simulator_model": _RANGES.get("checked_against_model"),
        "calls": stats["calls"],
        "corrected": stats["corrected"],
        "corrected_by_step": stats["by_step"],
        "unresolved": stats["unresolved"],
        "last_correction": last,
        "correction_us_max": round(stats["correction_us_max"], 1),
        "correction_us_mean": round(stats["correction_us_total"] / corrected, 1) if corrected else None,
        # The layer's own work, without time spent waiting for other daemon threads.
        "correction_cpu_us_max": round(stats["correction_cpu_us_max"], 1),
        "correction_cpu_us_mean": round(stats["correction_cpu_us_total"] / corrected, 1) if corrected else None,
        "calculations_per_correction_mean": round(stats["solves"] / corrected, 2) if corrected else None,
        "cut_short": stats["cut_short"],
        "time_limit_ms": round(TIME_LIMIT_S * 1000.0, 3),
    }


def _add_routes(router: Any) -> None:
    async def status_route() -> dict[str, Any]:
        return status()

    async def settings_route(request: Request) -> dict[str, Any]:
        global TIME_LIMIT_S
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            body = None
        low, high = TIME_LIMIT_RANGE_MS
        value = body.get("time_limit_ms") if isinstance(body, dict) and set(body) == {"time_limit_ms"} else None
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
            raise HTTPException(status_code=422, detail=f'expected {{"time_limit_ms": {low}..{high}}}')
        TIME_LIMIT_S = float(value) / 1000.0
        return status()

    setattr(status_route, _MARKER, VERSION)
    setattr(settings_route, _MARKER, VERSION)
    router.add_api_route(ROUTE_PREFIX + "/status", status_route, methods=["GET"])
    router.add_api_route(ROUTE_PREFIX + "/settings", settings_route, methods=["POST"])


def _remove_routes(router: Any) -> None:
    router.routes[:] = [
        route for route in router.routes
        if not getattr(getattr(route, "endpoint", None), _MARKER, None)
    ]


# --------------------------------------------------------------------- apply


def _check_shape(kinematics_class: Any, abstract: Any) -> None:
    ik_source = inspect.getsource(kinematics_class.ik)
    for needed in ("inverse_kinematics_safe", "automatic_body_yaw"):
        if needed not in ik_source:
            raise RuntimeError(f"AnalyticalKinematics.ik changed shape ({needed}); head-envelope must be reviewed")
    caller = inspect.getsource(abstract.Backend.update_target_head_joints_from_ik)
    for needed in ("self.head_kinematics.ik(pose, body_yaw=body_yaw)", "np.isnan(joints)"):
        if needed not in caller:
            raise RuntimeError("update_target_head_joints_from_ik changed shape; head-envelope must be reviewed")


def _apply_to(kinematics_class: Any, abstract: Any, router: Any | None,
              config_path: str, model_path: str | None) -> None:
    global _LOW, _HIGH, _check
    _check_shape(kinematics_class, abstract)
    ranges = load_ranges(config_path, model_path)
    original = kinematics_class.__dict__["ik"]
    wrapped = _wrap_ik(original)
    setattr(wrapped, _MARKER, VERSION)
    _LOW, _HIGH = ranges["low"], ranges["high"]
    _check = _make_check(_LOW, _HIGH)
    _RANGES.clear()
    _RANGES.update(ranges)
    _ORIGINAL["class"] = kinematics_class
    _ORIGINAL["ik"] = original
    kinematics_class.ik = wrapped
    if router is not None:
        _add_routes(router)
        _ROUTERS.append(router)


def apply() -> None:
    """Wrap the analytical kinematics and add the status route (idempotent)."""
    if _ORIGINAL:
        return
    from reachy_mini.daemon.app.routers import sdk_ws  # type: ignore[import-untyped]
    from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
    from reachy_mini.kinematics import analytical_kinematics  # type: ignore[import-untyped]

    config_path, model_path = _package_paths()
    _apply_to(analytical_kinematics.AnalyticalKinematics, abstract, sdk_ws.router, config_path, model_path)


def revert() -> None:
    global _LOW, _HIGH, _STATS, _check, TIME_LIMIT_S
    for router in _ROUTERS:
        _remove_routes(router)
    _ROUTERS.clear()
    if _ORIGINAL:
        _ORIGINAL["class"].ik = _ORIGINAL["ik"]
    _ORIGINAL.clear()
    _RANGES.clear()
    _LOW, _HIGH = np.full(6, -np.inf), np.full(6, np.inf)
    _check = _make_check(_LOW, _HIGH)
    _STATS = _new_stats()
    _HINTS.clear()
    TIME_LIMIT_S = DEFAULT_TIME_LIMIT_S


def is_applied() -> bool:
    return bool(_ORIGINAL)
