"""Turn towards the person: core logic, and the hook on the real stock methods.

The hook tests drive the daemon's own ``step_head_tracking``,
``set_tracking_face``, ``enable_head_tracking`` and
``update_target_head_joints_from_ik`` (only the tracker, the kinematics and the
motors are fakes), on both supported shapes: daemon 1.15.1 and Pollen's #1619.

Run directly: ``python tests/test_turn_towards_person.py``. Without
``REACHY_MINI_UPSTREAM_SRC`` it exports both daemon sources from
``upstream/reachy_mini`` (tag ``v1.15.1`` and #1619's ``957a6ff27d``) into
``tests/.daemon_src/`` and runs the hook tests once for each.
"""

from __future__ import annotations

import importlib
import math
import os
import re
import subprocess
import sys
import threading
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "turn_towards_person"
UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
APP = ROOT.parents[1] / "apps" / "reachy_mini_body_following" / "reachy_mini_body_following"
DAEMON_REFS = {"1.15.1": "v1.15.1", "pr1619": "957a6ff27d"}
sys.path.insert(0, str(LAYER))

import ttp_core as core  # noqa: E402

DEG = math.pi / 180.0


def _export(ref: str) -> Path:
    target = ROOT / "tests" / ".daemon_src" / ref
    if not (target / "src" / "reachy_mini").is_dir():
        target.mkdir(parents=True, exist_ok=True)
        archive = subprocess.run(
            ["git", "-C", str(UPSTREAM_REPO), "archive", ref, "src/reachy_mini"],
            check=True, capture_output=True,
        ).stdout
        subprocess.run(["tar", "-x", "-C", str(target)], input=archive, check=True)
    return target / "src"


# ---------------------------------------------------------------- pure core


class CoreTest(unittest.TestCase):
    def test_aim_ignores_changes_within_the_tolerance(self) -> None:
        aim = core.Aim(4 * DEG)
        self.assertTrue(aim.consider(0.0, 20 * DEG))
        self.assertFalse(aim.consider(5.0, 23.5 * DEG))
        self.assertAlmostEqual(aim.value(5.0), 20 * DEG)
        self.assertTrue(aim.consider(5.0, 24.5 * DEG))

    def test_reaim_is_min_jerk_and_its_duration_grows_with_the_angle(self) -> None:
        aim = core.Aim(4 * DEG)
        aim.consider(0.0, 36 * DEG)  # 0.4 s + 36/180 s = 0.6 s
        self.assertAlmostEqual(aim.value(0.3), 18 * DEG, places=9)  # symmetric midpoint
        self.assertTrue(aim.moving(0.59))
        self.assertAlmostEqual(aim.value(0.601), 36 * DEG)
        self.assertFalse(aim.moving(0.601))

    def test_aim_is_clamped_and_released_to_the_front(self) -> None:
        aim = core.Aim(4 * DEG)
        aim.consider(0.0, 175 * DEG)
        self.assertAlmostEqual(aim.target_rad, core.AIM_LIMIT_DEG * DEG)
        aim.reset()
        aim.consider(0.0, 30 * DEG)
        aim.release(10.0)
        self.assertAlmostEqual(aim.value(10.5), 15 * DEG, places=9)
        self.assertEqual(aim.value(11.0), 0.0)

    def _run_body(self, body: core.BodyCentring, aim_of_t, t0: float, t1: float) -> list[tuple[float, float]]:
        out = []
        t = t0
        while t < t1 + 1e-9:
            out.append((t, body.step(t, aim_of_t(t))))
            t = round(t + 0.02, 6)
        return out

    def test_zone_a_centres_the_body_calmly_on_a_steady_aim(self) -> None:
        body = core.BodyCentring()
        trace = self._run_body(body, lambda t: 25 * DEG, 0.0, 4.0)
        start = next(t for t, off in trace if off > 0.0)
        self.assertGreaterEqual(start, 0.98)  # two 0.5 s windows first
        self.assertLess(start, 1.1)
        self.assertAlmostEqual(trace[-1][1], 25 * DEG, places=6)
        steps = [b - a for (_, a), (_, b) in zip(trace, trace[1:])]
        # Smooth: min-jerk peak speed 1.875 x 25° / 1.5 s = 31°/s, 0.63° a tick.
        self.assertLess(max(steps), 0.7 * DEG)

    def test_body_does_not_turn_towards_a_side_the_head_is_leaving(self) -> None:
        """The 2026-12-08 case: about 25 deg for a second, then back quickly."""
        body = core.BodyCentring()

        def aim(t: float) -> float:
            # Already swinging back to -17 when the second window completes at 1 s.
            if t < 0.9:
                return 25 * DEG * min(t / 0.2, 1.0)
            return 25 * DEG - 42 * DEG * min((t - 0.9) / 0.4, 1.0)

        trace = self._run_body(body, aim, 0.0, 1.6)
        self.assertLessEqual(max(off for _, off in trace), 0.0 + 1e-9)

    def test_body_still_turns_when_the_head_stays(self) -> None:
        body = core.BodyCentring()
        trace = self._run_body(body, lambda t: 25 * DEG, 0.0, 4.0)
        self.assertAlmostEqual(trace[-1][1], 25 * DEG, places=6)

    def test_body_delay_is_adjustable(self) -> None:
        body = core.BodyCentring()
        self.assertAlmostEqual(body.delay_s, 1.0)
        body.set_delay_s(2.0)
        self.assertAlmostEqual(body.delay_s, 2.0)
        trace = self._run_body(body, lambda t: 25 * DEG, 0.0, 5.0)
        start = next(t for t, off in trace if off > 0.0)
        self.assertGreaterEqual(start, 1.98)
        self.assertLess(start, 2.1)

    def test_small_aim_changes_leave_the_body_alone(self) -> None:
        body = core.BodyCentring()
        trace = self._run_body(body, lambda t: 12 * DEG, 0.0, 5.0)
        self.assertTrue(all(off == 0.0 for _, off in trace))

    def test_zone_b_keeps_the_body_within_38_degrees_of_a_fast_aim(self) -> None:
        body = core.BodyCentring()
        aim = core.Aim(4 * DEG)
        aim.consider(0.0, 70 * DEG)
        trace = self._run_body(body, aim.value, 0.0, 1.0)
        # Zone B resends at most every 50 ms while the aim moves at up to
        # 166°/s, so the gap can briefly pass 40° by a few degrees (as in the
        # accepted app); once the aim stops it is 38°.
        worst = max(aim.value(t) - off for t, off in trace)
        self.assertLess(worst, 46 * DEG)
        self.assertAlmostEqual(70 * DEG - trace[-1][1], 38 * DEG, delta=0.6 * DEG)

    def test_release_brings_the_offset_back_to_zero(self) -> None:
        body = core.BodyCentring()
        self._run_body(body, lambda t: 25 * DEG, 0.0, 4.0)
        body.release(10.0)
        self.assertAlmostEqual(body.offset(10.75), 12.5 * DEG, places=6)
        self.assertEqual(body.offset(11.5), 0.0)

    def test_estimate_holds_the_latest_observation(self) -> None:
        est = core.PersonEstimate()
        self.assertIsNone(est.current())
        est.add(core.Observation("camera", 1.0, 0.3, 0.03))
        est.add(core.Observation("camera", 2.0, 0.4, 0.03))
        self.assertEqual(est.current().azimuth_rad, 0.4)


# --------------------------------------------------------- hook on the daemon


def _rz(deg: float) -> np.ndarray:
    a = deg * DEG
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])


def _pose(yaw_deg: float = 0.0, pitch_deg: float = 0.0, x: float = 0.0) -> np.ndarray:
    p = np.eye(4)
    b = pitch_deg * DEG
    ry = np.array([[math.cos(b), 0.0, math.sin(b)], [0.0, 1.0, 0.0], [-math.sin(b), 0.0, math.cos(b)]])
    p[:3, :3] = _rz(yaw_deg) @ ry
    p[0, 3] = x
    return p


def _yaw(pose: np.ndarray) -> float:
    return math.degrees(math.atan2(pose[1, 0], pose[0, 0]))


class FakeTracker:
    """Both tracker shapes: 1.15.1 (``latest()`` observation) and #1619 (seq'd target)."""

    def __init__(self) -> None:
        self.person_yaw_deg: float | None = None
        self.seq = 0
        self.backend: object | None = None  # the camera looks from its measured head

    def start(self, *_: object) -> None:
        pass

    def set_active(self, *_: object) -> None:
        pass

    def stop(self) -> None:
        pass

    def publish_head_pose(self, *_: object) -> None:
        pass

    def latest(self) -> object:
        if self.person_yaw_deg is None:
            return None
        self.seq += 1
        head = self.backend.current_head_pose
        relative = self.person_yaw_deg - _yaw(head)
        # The person's face is level: a head pitched down (positive pitch) sees
        # it above the image centre.
        head_pitch = math.asin(max(-1.0, min(1.0, -float(head[2, 0]))))
        y_norm = -math.tan(head_pitch) * 250.0 / 90.0
        return types.SimpleNamespace(
            # #1619 shape
            seq=self.seq, detected=True, rotation=_rz(self.person_yaw_deg), x=0.0, y=0.0, face_roll=0.0,
            # 1.15.1 shape: face pixel for the person's direction
            center=(-math.tan(relative * DEG) * 250.0 / 160.0, y_norm), roll=0.0, width=321, height=181,
            camera_matrix=np.array([[250.0, 0.0, 160.0], [0.0, 250.0, 90.0], [0.0, 0.0, 1.0]]),
            distortion=np.zeros(5), timestamp=0.0,
        )


class Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


@unittest.skipUnless(os.environ.get("REACHY_MINI_UPSTREAM_SRC"), "run via the version loop")
class HookTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        sys.path.insert(0, os.environ["REACHY_MINI_UPSTREAM_SRC"])
        from fastapi import APIRouter

        cls.abstract = importlib.import_module("reachy_mini.daemon.backend.abstract")
        cls.protocol = importlib.import_module("reachy_mini.io.protocol")
        cls.APIRouter = APIRouter
        base = cls.abstract.Backend
        abstract_methods = getattr(base, "__abstractmethods__", ())
        cls.Backend = type(
            "TestBackend", (base,), {name: (lambda *a, **k: None) for name in abstract_methods}
        )

    def setUp(self) -> None:
        import turn_towards_person as layer

        self.layer = importlib.reload(layer)
        self.router = self.APIRouter()
        self.layer._apply_to(self.Backend, self.abstract, self.router)
        self.clock = Clock()
        patcher = mock.patch("time.monotonic", self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self.layer.revert)
        self.b = self._backend()

    def _backend(self) -> object:
        b = object.__new__(self.Backend)
        b.logger = mock.Mock()
        b._tracking_lock = threading.Lock()
        b._tracking_enabled = False
        b._tracking_requested_weight = 1.0
        b._tracking_weight = 0.0
        b._tracking_alpha = 0.15
        b._tracking_p = 0.15
        b._tracking_max_step_rad = math.radians(1.8)
        b._tracking_lost_timeout = 2.0
        b._tracking_aim = None
        b._tracking_aim_rpy = None
        b._tracking_target_rpy = None
        b._tracking_target_pose = None
        b._tracking_seq = 0
        b._last_face_seen = None
        b._face_target = self.abstract.FaceTarget()
        b.T_head_cam = self.abstract.default_head_to_camera_transform()
        b.tracker = FakeTracker()
        b.tracker.backend = b
        b._tracker = b.tracker
        b._media_server = types.SimpleNamespace(camera_specs=None)
        b._speech_offsets = (0.0,) * 6
        b.target_head_pose = _pose(pitch_deg=-10.0, x=0.01)
        b.target_body_yaw = 0.0
        b.current_head_pose = np.eye(4)
        b._active_move_depth = 0
        b.ik_required = False
        b.motor_mode = self.protocol.MotorControlMode.Enabled
        b.get_motor_control_mode = lambda: b.motor_mode
        b.ik_calls = []

        def ik(pose: np.ndarray, body_yaw: float = 0.0) -> np.ndarray:
            b.ik_calls.append((pose.copy(), float(body_yaw)))
            return np.zeros(7)

        b.head_kinematics = types.SimpleNamespace(ik=ik)
        return b

    # ---- helpers

    def tick(self, seconds: float = 0.02, follow_head: bool = True) -> None:
        """Run control ticks; the measured head follows the command (perfect servo)."""
        end = self.clock.now + seconds
        while self.clock.now < end - 1e-9:
            self.clock.now = round(self.clock.now + 0.02, 6)
            self.b.step_head_tracking()
            self.b.update_target_head_joints_from_ik(self.b.target_head_pose, self.b.target_body_yaw)
            if follow_head:
                self.b.current_head_pose = self.b.ik_calls[-1][0]

    def last(self) -> tuple[np.ndarray, float]:
        return self.b.ik_calls[-1]

    def state(self) -> object:
        return self.layer._state_of(self.b)

    def start_tracking(self, weight: float = 1.0) -> None:
        self.assertTrue(self.b.enable_head_tracking(weight))

    def turn_mode(self) -> None:
        from fastapi import FastAPI
        from fastapi.testclient import TestClient

        app = FastAPI()
        app.state.daemon = types.SimpleNamespace(backend=self.b)
        app.include_router(self.router)
        client = TestClient(app)
        self.client = client
        return client

    # ---- tests

    def test_adapter_matches_the_daemon_version(self) -> None:
        expected = "rpy" if "_tracking_target_rpy" in Path(self.abstract.__file__).read_text() else "pose"
        self.assertEqual(self.layer._ADAPTER["name"], expected)

    def test_track_mode_leaves_the_head_to_pollen_and_centres_the_body(self) -> None:
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 25.0
        self.tick(0.1)
        state = self.state()
        self.assertEqual(state.mode, self.layer.TRACK)
        person = state.estimate.current()
        self.assertIsNotNone(person)
        self.assertAlmostEqual(math.degrees(person.azimuth_rad), 25.0, delta=1.0)
        # The stock face aim is blended in exactly as without the layer.
        pose, _ = self.last()
        self.assertIsNotNone(self.b._tracking_aim)
        self.assertGreater(self.b._tracking_weight, 0.0)
        self.tick(4.0)
        pose, body = self.last()
        self.assertAlmostEqual(math.degrees(body), math.degrees(state.aim_rad), delta=0.5)
        self.assertAlmostEqual(math.degrees(body), 25.0, delta=1.5)
        self.assertAlmostEqual(_yaw(pose), 25.0, delta=3.0)  # Pollen's head on the face

    def test_turn_mode_turns_the_apps_pose_and_keeps_its_pitch(self) -> None:
        client = self.turn_mode()
        status = client.post(self.layer.ROUTE_PREFIX + "/enable").json()
        self.assertEqual(status["head_mode"], "turn towards the person")
        self.assertTrue(self.b._tracking_enabled)
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(3.0)
        pose, _ = self.last()
        aim = self.state().aim_rad
        self.assertAlmostEqual(math.degrees(aim), 30.0, delta=1.5)
        expected = self.layer._rotate_z(self.b.target_head_pose, aim)
        np.testing.assert_allclose(pose, expected, atol=1e-9)  # turned app pose, no face aim
        self.assertGreater(self.b._tracking_weight, 0.0)  # stock weight restored after IK

    def test_a_pause_passes_the_app_pose_through_and_holds_the_aim(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(3.0)
        aim = self.state().aim_rad
        self.b.enable_head_tracking(0.0)  # the Conversation app's pause
        self.b.tracker.person_yaw_deg = None
        self.tick(0.04)
        pose, _ = self.last()
        np.testing.assert_allclose(pose, self.b.target_head_pose, atol=1e-12)
        self.assertEqual(self.state().aim_rad, aim)
        self.b.enable_head_tracking(1.0)  # resume: weight-only, mode kept
        self.assertEqual(self.state().mode, self.layer.TURN)
        self.tick(0.1)
        partial = abs(_yaw(self.last()[0]))
        self.tick(0.4)
        self.assertLess(partial, abs(_yaw(self.last()[0])))  # fades back in
        self.assertAlmostEqual(_yaw(self.last()[0]), math.degrees(aim), delta=0.5)

    def test_a_fresh_stock_enable_selects_track_my_face(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.disable_head_tracking()
        self.b._tracker = self.b.tracker
        with mock.patch.object(self.abstract, "FaceTracker", lambda *a, **k: self.b.tracker):
            self.start_tracking()
        self.assertEqual(self.state().mode, self.layer.TRACK)

    def test_mode_switch_cross_fades(self) -> None:
        client = self.turn_mode()
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(3.0)
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        yaws = []
        for _ in range(30):
            self.tick(0.02)
            yaws.append(_yaw(self.last()[0]))
        steps = [abs(b - a) for a, b in zip(yaws, yaws[1:])]
        self.assertLess(max(steps), 3.0)

    def test_tracking_off_eases_aim_and_body_back_to_the_front(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(4.0)
        self.assertGreater(self.state().offset_rad, 25 * DEG)
        self.b.disable_head_tracking()
        self.tick(0.5)
        self.assertGreater(self.state().aim_rad, 5 * DEG)  # easing, not a jump
        self.tick(1.2)
        self.assertEqual(self.state().aim_rad, 0.0)
        self.assertEqual(self.state().offset_rad, 0.0)
        np.testing.assert_allclose(self.last()[0], self.b.target_head_pose, atol=1e-12)
        self.assertIsNone(self.state().estimate.current())

    def test_motors_off_resets_at_once(self) -> None:
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(4.0)
        self.b.motor_mode = self.protocol.MotorControlMode.Disabled
        self.tick(0.02)
        self.assertEqual((self.state().aim_rad, self.state().offset_rad), (0.0, 0.0))

    def test_person_lost_returns_to_the_front_in_turn_mode_too(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(3.0)
        self.assertGreater(math.degrees(self.state().aim_rad), 25.0)
        self.b.tracker.person_yaw_deg = None
        self.tick(5.0)
        self.assertAlmostEqual(self.state().aim_rad, 0.0, places=4)
        self.assertEqual(self.state().mode, self.layer.TURN)  # the mode stays

    def test_turn_mode_follows_stock_tracking_with_no_tolerance(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.tracker.person_yaw_deg = 20.0
        self.tick(3.0)
        self.b.tracker.person_yaw_deg = 22.0  # a 2 degree move: followed too
        self.tick(2.0)
        self.assertAlmostEqual(math.degrees(self.state().aim_rad), 22.0, delta=0.5)
        pose, _ = self.last()
        self.assertAlmostEqual(_yaw(pose), math.degrees(self.state().aim_rad), delta=0.01)
        # Level: the app's pitch, not the stock tracking pitch towards the face.
        np.testing.assert_allclose(pose, self.layer._rotate_z(self.b.target_head_pose, self.state().aim_rad), atol=1e-9)

    def test_person_lost_returns_to_the_front_in_track_mode(self) -> None:
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(3.0)
        sightings = self.state().sightings
        self.b.tracker.person_yaw_deg = None
        self.tick(4.0)
        self.assertAlmostEqual(self.state().aim_rad, 0.0, places=5)
        self.assertEqual(self.state().sightings, sightings)  # the reset is not a sighting

    def test_daemon_moves_start_where_the_robot_is_and_play_around_the_aim(self) -> None:
        client = self.turn_mode()
        client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(4.0)
        head_turn, blend, offset = self.state().applied()
        present = self.layer._rotate_z(self.b.target_head_pose, head_turn)
        move = self.abstract.GotoMove(
            start_head_pose=present, target_head_pose=_pose(),
            start_antennas=np.zeros(2), target_antennas=None,
            start_body_yaw=offset, target_body_yaw=0.0, duration=1.0,
            method=self.abstract.InterpolationTechnique.MIN_JERK,
        )
        head0, _, body0 = move.evaluate(0.0)
        # Re-turned by the layer, the move's first command is the present pose.
        np.testing.assert_allclose(self.layer._rotate_z(head0, head_turn * blend), present, atol=1e-9)
        self.assertAlmostEqual(body0 + offset, offset)
        head1, _, body1 = move.evaluate(1.0)
        self.assertAlmostEqual(body1 + offset, offset)  # "body at 0" ends on the aim

    def test_settings_route(self) -> None:
        client = self.turn_mode()
        status = client.post(
            self.layer.ROUTE_PREFIX + "/settings", json={"body_centring": False}
        ).json()
        self.assertFalse(status["settings"]["body_centring"])
        self.assertEqual(status["settings"]["body_delay_s"], 1.5)  # owner default
        status = client.post(self.layer.ROUTE_PREFIX + "/settings", json={"body_delay_s": 2}).json()
        self.assertEqual(status["settings"]["body_delay_s"], 2.0)
        self.assertEqual(
            client.post(self.layer.ROUTE_PREFIX + "/settings", json={"body_delay_s": 9}).status_code, 422
        )
        self.assertNotIn("tolerance_deg", status["settings"])  # removed 2026-12-08
        bad = client.post(self.layer.ROUTE_PREFIX + "/settings", json={"tolerance_deg": 3})
        self.assertEqual(bad.status_code, 422)
        self.assertEqual(client.post(self.layer.ROUTE_PREFIX + "/settings", json={"x": 1}).status_code, 422)
        self.assertEqual(client.get(self.layer.ROUTE_PREFIX + "/status").status_code, 200)

    def test_a_rejected_settings_request_changes_nothing(self) -> None:
        client = self.turn_mode()
        route = self.layer.ROUTE_PREFIX + "/settings"
        before = client.get(self.layer.ROUTE_PREFIX + "/status").json()["settings"]
        for body in (
            {"follow_speed": 0.3, "body_centring": "yes"},
            {"pitch_trim_deg": True},
            {"follow_speed": "nan"},
            {"pitch_trim_deg": 5, "x": 1},
        ):
            self.assertEqual(client.post(route, json=body).status_code, 422, body)
        after = client.get(self.layer.ROUTE_PREFIX + "/status").json()["settings"]
        self.assertEqual(after, before)

    def test_pitch_trim_defaults_to_9_degrees_and_is_live(self) -> None:
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 9.0)
        client = self.turn_mode()
        attr = "_tracking_alpha" if self.layer._ADAPTER["name"] == "pose" else "_tracking_p"
        first = client.get(self.layer.ROUTE_PREFIX + "/status").json()
        self.assertEqual(first["settings"]["follow_speed"], 0.25)
        self.assertEqual(getattr(self.b, attr), 0.25)
        route = self.layer.ROUTE_PREFIX + "/settings"
        status = client.post(route, json={"pitch_trim_deg": 5, "follow_speed": 0.25}).json()
        self.assertEqual(status["settings"]["pitch_trim_deg"], 5.0)
        self.assertEqual(status["settings"]["follow_speed"], 0.25)
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 5.0)
        attr = "_tracking_alpha" if self.layer._ADAPTER["name"] == "pose" else "_tracking_p"
        self.assertEqual(getattr(self.b, attr), 0.25)
        for bad in ({"pitch_trim_deg": 30}, {"follow_speed": 0.9}, {"pitch_trim_deg": 5, "follow_speed": "x"}):
            self.assertEqual(client.post(route, json=bad).status_code, 422, bad)
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 5.0)

    def test_revert_restores_pollens_pitch_trim(self) -> None:
        self.layer.revert()
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 15.0)
        self.layer._apply_to(self.Backend, self.abstract, self.router)

    def _enable_refused(self, reason: str) -> None:
        client = self.turn_mode()
        response = client.post(self.layer.ROUTE_PREFIX + "/enable")
        self.assertEqual(response.status_code, 409)
        self.assertIn(reason, response.json()["detail"])
        self.assertFalse(self.b._tracking_enabled)  # the camera tracker never started
        status = client.get(self.layer.ROUTE_PREFIX + "/status").json()
        self.assertEqual(status["head_mode"], "track my face")

    def test_enable_refuses_with_motors_disabled(self) -> None:
        self.b.motor_mode = self.protocol.MotorControlMode.Disabled
        self._enable_refused("not enabled")

    def test_enable_refuses_with_the_head_folded(self) -> None:
        self.b.current_head_pose = np.array(
            [[0.911, 0.004, 0.413, -0.021], [-0.004, 1.0, -0.001, 0.001],
             [-0.413, -0.001, 0.911, -0.044], [0.0, 0.0, 0.0, 1.0]]
        )  # Pollen's SLEEP_HEAD_POSE
        self._enable_refused("not clear of the body")

    def test_enable_refuses_while_the_wake_up_move_runs(self) -> None:
        self.b._active_move_depth = 1
        self._enable_refused("move is still running")

    def test_enable_refuses_when_the_motor_mode_cannot_be_read(self) -> None:
        def broken() -> None:
            raise RuntimeError("serial")
        self.b.get_motor_control_mode = broken
        self._enable_refused("cannot be read")

    def test_unreadable_motor_mode_counts_as_motors_off(self) -> None:
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(4.0)

        def broken() -> None:
            raise RuntimeError("serial")
        self.b.get_motor_control_mode = broken
        self.tick(0.02)
        self.assertEqual((self.state().aim_rad, self.state().offset_rad), (0.0, 0.0))

    def test_body_centring_off_keeps_the_app_body_angle(self) -> None:
        self.start_tracking()
        self.state().body_centring = False
        self.b.tracker.person_yaw_deg = 30.0
        self.tick(4.0)
        self.assertEqual(self.last()[1], 0.0)

    def test_other_layers_markers_survive(self) -> None:
        sys.path.insert(0, str(ROOT / "layers" / "face_loss_return"))
        self.layer.revert()
        flr = importlib.import_module("face_loss_return")
        flr._apply_to_class(self.Backend)
        self.addCleanup(flr.revert)
        self.layer._apply_to(self.Backend, self.abstract, self.router)
        step = self.Backend.step_head_tracking
        self.assertEqual(getattr(step, "__face_loss_return__", None), flr.VERSION)
        self.assertEqual(getattr(step, self.layer._MARKER), self.layer.VERSION)


def main() -> int:
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        return 0 if unittest.main(exit=False).result.wasSuccessful() else 1
    status = 0
    print("== core", flush=True)
    result = unittest.main(exit=False, argv=[sys.argv[0], "CoreTest"]).result
    status |= 0 if result.wasSuccessful() else 1
    for name, ref in DAEMON_REFS.items():
        print(f"== hook on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)))
        status |= subprocess.run(
            [sys.executable, __file__, "HookTest"], env=env
        ).returncode
    return status


if __name__ == "__main__":
    sys.exit(main())
