"""aim-frames on the REAL stock tracking step and IK entry of each supported daemon.

Run directly: ``python tests/test_aim_frames.py`` (exports each daemon version
from ``upstream/reachy_mini`` into ``tests/.daemon_src`` and runs once per
version). Only the hardware is faked: ``step_head_tracking``,
``clear_tracking_aim``, ``update_target_head_joints_from_ik`` (with a fake IK
solver that records the pose it is given) and ``GotoMove`` are the real
daemon code. A face is "seen" by setting the stock tracking target directly,
as the detector would, so the stock smoothing and face-loss timers run.
"""

from __future__ import annotations

import asyncio
import importlib
import math
import os
import subprocess
import sys
import threading
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "aim_frames"
UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
# 1.16.0: the robot. main: Pollen's next release (#1619, #1396, #1610, #1611).
DAEMON_REFS = {"1.16.0": "v1.16.0", "main-2026-12-08": "c0fa275a64"}
sys.path.insert(0, str(LAYER))

TICK_S = 0.02  # the robot's 50 Hz control loop
FOLLOW = 0.25  # follow speed set by face-tracking-tuning on the robot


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


def _rot(yaw_deg: float = 0.0, pitch_deg: float = 0.0, roll_deg: float = 0.0) -> np.ndarray:
    """Extrinsic xyz rotation, as the daemon's ``create_head_pose``."""
    a, b, c = (math.radians(v) for v in (yaw_deg, pitch_deg, roll_deg))
    rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[math.cos(b), 0.0, math.sin(b)], [0.0, 1.0, 0.0], [-math.sin(b), 0.0, math.cos(b)]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(c), -math.sin(c)], [0.0, math.sin(c), math.cos(c)]])
    return rz @ ry @ rx


def _pose(yaw_deg: float = 0.0, pitch_deg: float = 0.0, roll_deg: float = 0.0, z: float = 0.0) -> np.ndarray:
    p = np.eye(4)
    p[:3, :3] = _rot(yaw_deg, pitch_deg, roll_deg)
    p[2, 3] = z
    return p


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    relative = a[:3, :3].T @ b[:3, :3]
    return math.degrees(math.acos(float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))))


def _yaw_deg(p: np.ndarray) -> float:
    return math.degrees(math.atan2(p[1, 0], p[0, 0]))


def _pitch_deg(p: np.ndarray) -> float:
    return math.degrees(math.asin(-float(np.clip(p[2, 0], -1.0, 1.0))))


class Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


class Mode:
    def __init__(self, value: str) -> None:
        self.value = value


@unittest.skipUnless(os.environ.get("REACHY_MINI_UPSTREAM_SRC"), "run via the version loop")
class AimFramesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        sys.path.insert(0, os.environ["REACHY_MINI_UPSTREAM_SRC"])
        cls.abstract = importlib.import_module("reachy_mini.daemon.backend.abstract")
        cls.interpolation = importlib.import_module("reachy_mini.utils.interpolation")
        cls.goto = importlib.import_module("reachy_mini.motion.goto")
        base = cls.abstract.Backend
        abstract_methods = getattr(base, "__abstractmethods__", ())
        cls.Backend = type(
            "TestBackend", (base,), {name: (lambda *a, **k: None) for name in abstract_methods}
        )

    def setUp(self) -> None:
        import aim_frames as layer

        self.layer = importlib.reload(layer)
        self.original_goto = self.abstract.GotoMove
        self.layer._apply_to(self.Backend, self.abstract, self.interpolation, None)
        self.addCleanup(self.layer.revert)
        self.rpy = self.layer._ADAPTER["name"] == "rpy"
        self.clock = Clock()
        patcher = mock.patch("time.monotonic", self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)

    # ------------------------------------------------------------ fixtures

    def _backend(self, app_pose: np.ndarray | None = None) -> object:
        b = object.__new__(self.Backend)
        b.logger = mock.Mock()
        b._tracking_lock = threading.Lock()
        b._tracking_enabled = True
        b._tracking_requested_weight = 1.0
        b._tracking_weight = 0.0
        b._tracking_lost_timeout = 2.0
        b._tracker = None
        b._face_target = self.abstract.FaceTarget()
        b._last_face_seen = None
        b._tracking_aim = None
        b._tracking_target_pose = None
        if self.rpy:
            b._tracking_p = FOLLOW
            b._tracking_max_step_rad = math.radians(1.8)
            b._tracking_aim_rpy = None
            b._tracking_target_rpy = None
            b._tracking_seq = 0
        else:
            b._tracking_alpha = FOLLOW
        b._speech_offsets = (0.0,) * 6
        b._last_ik_error_log = 0.0
        b.target_head_pose = np.eye(4) if app_pose is None else app_pose
        b.target_body_yaw = 0.0
        b.target_head_joint_positions = None
        b.ik_required = False
        b.mode = "enabled"
        b.get_motor_control_mode = lambda: Mode(b.mode)
        b.ik_poses = []
        b._active_move_depth = 0  # Pollen's is_move_running reads it

        class Kinematics:
            def ik(_self, pose: np.ndarray, body_yaw: float = 0.0) -> np.ndarray:
                b.ik_poses.append(np.array(pose))
                return np.zeros(7)

        b.head_kinematics = Kinematics()
        # The measured head: the last pose given to IK (perfect motors).
        b.get_current_head_pose = lambda: b.ik_poses[-1] if b.ik_poses else np.eye(4)
        b.get_present_head_pose = b.get_current_head_pose
        b.get_present_body_yaw = lambda: 0.0
        b.get_present_antenna_joint_positions = lambda: [0.0, 0.0]
        return b

    def _see(self, b: object, yaw_deg: float, pitch_deg: float = 0.0) -> None:
        """A detection of a face in this world direction, as the detector reports it."""
        with b._tracking_lock:
            if self.rpy:
                b._tracking_target_rpy = (0.0, math.radians(pitch_deg), math.radians(yaw_deg))
            else:
                b._tracking_target_pose = _pose(yaw_deg, pitch_deg)
            b._tracking_weight = b._tracking_requested_weight
            b._last_face_seen = self.clock.now

    def _tick(self, b: object, face: tuple[float, float] | None = None) -> np.ndarray:
        self.clock.now += TICK_S
        if face is not None:
            self._see(b, *face)
        self.Backend.step_head_tracking(b)
        self.Backend.update_target_head_joints_from_ik(b)
        return b.ik_poses[-1]

    def _run(self, b: object, seconds: float, face: tuple[float, float] | None = None) -> list[np.ndarray]:
        return [self._tick(b, face) for _ in range(round(seconds / TICK_S))]

    def _frame(self, b: object, frame: str) -> None:
        state = self.layer._ensure_state(b)
        with state.lock:
            state.frame = frame

    def _aim_yaw(self, b: object) -> float:
        return math.degrees(self.layer.yaw_of(self.layer._ensure_state(b).face_aim))

    def _lease(self, b: object) -> None:
        """What POST /control does."""
        state = self.layer._ensure_state(b)
        with state.lock:
            state.lease_until = self.clock.now + state.lease_s

    def _tracked(self, frame: str = "towards", app: np.ndarray | None = None, yaw: float = 35.0) -> object:
        b = self._backend(_pose(pitch_deg=10.0) if app is None else app)
        self._frame(b, frame)
        self._run(b, 4.0, face=(yaw, 0.0))
        return b

    def _max_step(self, heads: list[np.ndarray]) -> float:
        return max(_angle_deg(a, c) for a, c in zip(heads, heads[1:]))

    # --------------------------------------------------------------- tests

    def test_absolute_is_stock(self) -> None:
        app = _pose(yaw_deg=-10.0, pitch_deg=5.0)
        with_layer = self._backend(app)
        heads = self._run(with_layer, 3.0, face=(40.0, -10.0))
        self.layer.revert()
        stock = self._backend(app)
        stock_heads = self._run(stock, 3.0, face=(40.0, -10.0))
        for a, c in zip(heads, stock_heads):
            np.testing.assert_allclose(a, c, atol=1e-12)

    def test_towards_turns_the_app_pose_to_the_level_aim(self) -> None:
        nod = _pose(pitch_deg=15.0, z=0.01)
        b = self._backend(nod)
        self._frame(b, "towards")
        head = self._run(b, 4.0, face=(40.0, -10.0))[-1]
        self.assertAlmostEqual(_yaw_deg(head), 40.0, delta=0.05)
        self.assertAlmostEqual(_pitch_deg(head), 15.0, delta=0.05)  # the app's, not the face's
        self.assertAlmostEqual(head[2, 3], 0.01, delta=1e-9)  # the lift stays a lift

    def test_centred_plays_the_app_pose_around_the_face_aim(self) -> None:
        nod = _pose(pitch_deg=15.0)
        b = self._backend(nod)
        self._frame(b, "centred")
        head = self._run(b, 4.0, face=(40.0, -10.0))[-1]
        np.testing.assert_allclose(head[:3, :3], _rot(40.0, -10.0) @ _rot(pitch_deg=15.0), atol=2e-3)
        # Neutral app pose: exactly stock face tracking's aim.
        b.target_head_pose = np.eye(4)
        head = self._tick(b, face=(40.0, -10.0))
        self.assertLess(_angle_deg(head, _pose(40.0, -10.0)), 0.1)

    def test_paused_tracking_holds_the_face_aim(self) -> None:
        b = self._backend(_pose(roll_deg=10.0))
        self._frame(b, "towards")
        self._run(b, 4.0, face=(40.0, 0.0))
        b.enable_head_tracking  # noqa: B018 - stock pause is weight 0 + clear
        with b._tracking_lock:
            b._tracking_requested_weight = 0.0
            b.clear_tracking_aim()
        heads = self._run(b, 5.0)
        self.assertIsNone(b._tracking_aim)
        self.assertAlmostEqual(_yaw_deg(heads[-1]), 40.0, delta=0.05)
        self.assertEqual(self.layer._ensure_state(b).source, "held")

    def test_resume_after_a_pause_starts_from_the_held_aim(self) -> None:
        b = self._backend(_pose(pitch_deg=20.0))  # a big app movement
        self._frame(b, "centred")
        self._run(b, 4.0, face=(40.0, 0.0))
        with b._tracking_lock:
            b._tracking_requested_weight = 0.0
            b.clear_tracking_aim()
        before = self._run(b, 0.5)
        with b._tracking_lock:
            b._tracking_requested_weight = 1.0
        after = self._run(b, 1.0, face=(40.0, 0.0))
        self.assertLess(self._max_step(before[-1:] + after), 0.5)

    def test_face_loss_returns_to_the_centre_aim(self) -> None:
        app = _pose(pitch_deg=10.0)
        b = self._backend(app)
        self._frame(b, "towards")
        self._run(b, 4.0, face=(40.0, 0.0))
        heads = self._run(b, 8.0)  # no face: stock 2 s timeout, return, hand-back
        self.assertLess(_angle_deg(heads[-1], app), 0.1)
        self.assertAlmostEqual(_pitch_deg(heads[-1]), 10.0, delta=0.05)

    def test_tracking_off_glides_to_the_centre_at_40_deg_s(self) -> None:
        b = self._backend()
        self._frame(b, "towards")
        self._run(b, 4.0, face=(60.0, 0.0))
        b.disable_head_tracking()
        heads = self._run(b, 3.0)
        self.assertLessEqual(self._max_step(heads), 40.0 * TICK_S + 0.01)
        self.assertLess(_angle_deg(heads[-1], np.eye(4)), 0.1)

    def test_frame_switch_cross_fades(self) -> None:
        b = self._backend(_pose(pitch_deg=10.0))
        warm = self._run(b, 4.0, face=(40.0, -10.0))  # absolute: stock tracking
        self._frame(b, "towards")
        heads = warm[-1:] + self._run(b, 1.0, face=(40.0, -10.0))
        self._frame(b, "centred")
        heads += self._run(b, 1.0, face=(40.0, -10.0))
        self._frame(b, "absolute")
        heads += self._run(b, 1.0, face=(40.0, -10.0))
        # 20 deg of difference at most, spread over 0.5 s: under 1 deg per tick.
        self.assertLess(self._max_step(heads), 1.0)

    def test_motors_off_resets_to_absolute(self) -> None:
        b = self._backend()
        self._frame(b, "towards")
        self._run(b, 4.0, face=(40.0, 0.0))
        b.mode = "disabled"
        self._run(b, 0.1)
        state = self.layer._ensure_state(b)
        self.assertEqual(state.frame, "absolute")
        self.assertEqual(state.weights["absolute"], 1.0)
        np.testing.assert_allclose(state.face_aim, np.eye(3))

    def test_scripted_moves_switch_to_absolute_without_moving(self) -> None:
        b = self._backend(_pose(pitch_deg=10.0))
        self._frame(b, "towards")
        head = self._run(b, 4.0, face=(40.0, 0.0))[-1]
        b._media_server = None
        b._quiesce_aim_sources()  # what goto_sleep and reset_to_init do first
        self.assertEqual(self.layer._ensure_state(b).frame, "absolute")
        after = self._tick(b)
        self.assertLess(_angle_deg(head, after), 1e-6)
        b2 = self._backend(_pose(pitch_deg=10.0))
        self._frame(b2, "towards")
        self._run(b2, 4.0, face=(40.0, 0.0))
        b2.is_awake_at_init_pose = lambda: True
        b2._on_wake_up_callback = None
        with mock.patch("asyncio.sleep", new=mock.AsyncMock()):
            asyncio.run(b2.wake_up())
        self.assertEqual(self.layer._ensure_state(b2).frame, "absolute")

    def test_goto_starts_from_the_app_frame(self) -> None:
        b = self._backend(_pose(pitch_deg=10.0))
        self._frame(b, "centred")
        head = self._run(b, 4.0, face=(40.0, -10.0))[-1]
        move = self.abstract.GotoMove(
            start_head_pose=head, target_head_pose=np.eye(4), start_body_yaw=0.0,
            target_body_yaw=0.0, start_antennas=np.zeros(2), target_antennas=None,
            duration=1.0, method="minjerk",
        )
        self.assertIsInstance(move, self.original_goto)
        start = move.evaluate(0.0)[0]
        self.assertLess(_angle_deg(start, _pose(pitch_deg=10.0)), 1e-6)

    def test_goto_right_after_a_frame_switch_does_not_jump(self) -> None:
        """An app switches frame, then starts a move at once (cross-fade not begun)."""
        for frame in ("towards", "centred"):
            b = self._backend(np.eye(4))
            heads = self._run(b, 4.0, face=(35.0, -8.0))  # absolute: stock tracking
            self._frame(b, frame)
            move = self.abstract.GotoMove(
                start_head_pose=b.get_present_head_pose(), target_head_pose=_pose(pitch_deg=15.0),
                start_body_yaw=0.0, target_body_yaw=0.0, start_antennas=np.zeros(2),
                target_antennas=None, duration=1.0, method="minjerk",
            )
            for i in range(1, 76):
                b.target_head_pose = move.evaluate(min(i * TICK_S, 1.0))[0]
                heads.append(self._tick(b, face=(35.0, -8.0)))
            # The nod moves up/down; nothing should swing the head sideways.
            swing = max(abs(_yaw_deg(h) - _yaw_deg(heads[-80])) for h in heads[-80:])
            self.assertLess(swing, 1.0, frame)

    def test_compose_and_uncompose_are_inverse(self) -> None:
        aim = _rot(35.0, -12.0, 3.0)
        app = _pose(-20.0, 8.0, -5.0, z=0.012)
        app[0, 3], app[1, 3] = 0.004, -0.003
        for frame in ("absolute", "centred", "towards"):
            back = self.layer.uncompose(frame, aim, self.layer.compose(frame, aim, app))
            np.testing.assert_allclose(back, app, atol=1e-12)

    def test_level_aim_keeps_only_the_horizontal_direction(self) -> None:
        level = self.layer.level_aim(_rot(35.0, -12.0, 3.0))
        np.testing.assert_allclose(level, _rot(35.0), atol=1e-12)

    # ------------------------------------------------- step 2: moves (cases 1-17)

    def test_case1_face_visible_during_a_move_is_followed(self) -> None:
        b = self._tracked()
        b._active_move_depth = 1
        self._run(b, 2.0, face=(35.0, 0.0))
        self.assertTrue(self.layer._ensure_state(b).status()["move_in_progress"])
        b._active_move_depth = 0
        self._run(b, 3.0, face=(35.0, 0.0))
        self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self.assertEqual(self.layer._ensure_state(b).source, "tracking")

    def test_case2_face_lost_during_a_move_is_held_until_its_end(self) -> None:
        b = self._tracked()
        b._active_move_depth = 1
        self._run(b, 1.0, face=(35.0, 0.0))
        for _ in range(round(3.0 / TICK_S)):  # 3 s without a face, still moving
            self._tick(b)
            self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self.assertTrue(self.layer._ensure_state(b).status()["face_loss_timer_paused"])

    def _lost_then_end(self) -> object:
        b = self._tracked()
        b._active_move_depth = 1
        self._run(b, 1.0, face=(35.0, 0.0))
        self._run(b, 3.0)
        b._active_move_depth = 0
        return b

    def test_case3_face_back_in_place_after_the_move_is_followed(self) -> None:
        b = self._lost_then_end()
        self._run(b, 1.0)
        self._run(b, 4.0, face=(35.0, 0.0))
        self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)

    def test_case4_other_face_after_the_move_is_followed(self) -> None:
        b = self._lost_then_end()
        self._run(b, 1.0)
        self._run(b, 5.0, face=(-10.0, 0.0))  # stock's pick
        self.assertAlmostEqual(self._aim_yaw(b), -10.0, delta=0.2)

    def test_case5_no_face_returns_to_centre_2s_after_the_end(self) -> None:
        b = self._lost_then_end()
        status = self.layer._ensure_state(b).status()
        for _ in range(round(1.9 / TICK_S)):
            self._tick(b)
            self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self.assertGreater(self.layer._ensure_state(b).status()["search_remaining_s"], 0.0)
        self._run(b, 1.0)
        self.assertLess(self._aim_yaw(b), 34.0)  # the return has begun
        heads = self._run(b, 8.0)
        self.assertLess(abs(self._aim_yaw(b)), 0.1)
        self.assertAlmostEqual(_pitch_deg(heads[-1]), 10.0, delta=0.05)  # the app's pose stays
        self.assertIsNotNone(status)

    def test_case6_lease_holds_and_ends_half_a_second_after_the_last_renewal(self) -> None:
        b = self._tracked()
        for i in range(round(4.0 / TICK_S)):
            if i % 5 == 0:
                self._lease(b)
            self._tick(b, face=(35.0, 0.0) if i * TICK_S < 1.0 else None)
            self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        status = self.layer._ensure_state(b).status()
        self.assertEqual(status["move_reason"], "lease")
        last = self.layer._ensure_state(b).lease_until - 0.5
        while self.clock.now < last + 0.5 + 1.95:
            self._tick(b)
            self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self.assertFalse(self.layer._ensure_state(b).status()["move_in_progress"])
        self._run(b, 1.0)
        self.assertLess(self._aim_yaw(b), 34.0)

    def test_case7_without_a_move_the_loss_return_starts_after_2s(self) -> None:
        b = self._tracked()
        for _ in range(round(1.9 / TICK_S)):
            self._tick(b)
        self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self._run(b, 1.0)
        self.assertLess(self._aim_yaw(b), 34.0)

    def test_case8_a_second_move_during_the_search_restarts_it(self) -> None:
        b = self._lost_then_end()
        self._run(b, 1.0)
        b._active_move_depth = 1
        self._run(b, 2.0)
        b._active_move_depth = 0
        for _ in range(round(1.9 / TICK_S)):
            self._tick(b)
            self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)

    def test_case9_a_face_moving_during_a_move_is_followed(self) -> None:
        b = self._tracked()
        b._active_move_depth = 1
        self._run(b, 4.0, face=(-10.0, 0.0))
        self.assertAlmostEqual(self._aim_yaw(b), -10.0, delta=0.2)

    def test_case10_a_move_does_not_bring_back_a_face_already_lost(self) -> None:
        b = self._tracked()
        self._run(b, 2.04)  # lost for just over 2 s: stock's return has just begun
        before = self._aim_yaw(b)
        self.assertLess(before, 34.0)
        b._active_move_depth = 1
        self._run(b, 1.0)
        self.assertLess(self._aim_yaw(b), before - 1.0)
        self._run(b, 3.0)  # still moving: the hand-back finishes as without a move
        self.assertIsNone(b._tracking_aim)

    def test_case11_pause_during_a_move_holds_and_the_end_changes_nothing(self) -> None:
        b = self._tracked()
        b._active_move_depth = 1
        self._run(b, 0.5, face=(35.0, 0.0))
        with b._tracking_lock:
            b._tracking_requested_weight = 0.0
            b.clear_tracking_aim()
        self._run(b, 1.0)
        b._active_move_depth = 0
        heads = self._run(b, 5.0)
        self.assertAlmostEqual(self._aim_yaw(b), 35.0, delta=0.1)
        self.assertLess(self._max_step(heads), 1e-3)

    def _absolute_goto(self, b: object, target: np.ndarray, face: tuple[float, float] | None) -> tuple[list, list]:
        move = self.abstract.GotoMove(
            start_head_pose=b.get_present_head_pose(), target_head_pose=target,
            start_body_yaw=0.0, target_body_yaw=0.0, start_antennas=np.zeros(2),
            target_antennas=None, duration=1.0, method="minjerk",
        )
        b._active_move_depth = 1
        heads, given = [], []
        for i in range(1, 51):
            b.target_head_pose = move.evaluate(i * TICK_S)[0]
            given.append(b.target_head_pose)
            heads.append(self._tick(b, face=face))
        b._active_move_depth = 0
        return heads, given

    def test_case12_absolute_move_is_played_exactly(self) -> None:
        b = self._backend(np.eye(4))
        warm = self._run(b, 4.0, face=(40.0, 0.0))  # absolute: stock tracking
        self.assertAlmostEqual(_yaw_deg(warm[-1]), 40.0, delta=0.5)
        heads, given = self._absolute_goto(b, _pose(pitch_deg=10.0), face=(40.0, 0.0))
        for head, app in zip(heads, given):
            np.testing.assert_allclose(head, app, atol=1e-9)  # no pull towards the face
        self.assertLess(_angle_deg(warm[-1], heads[0]), 0.1)  # starts where the head was
        self.assertTrue(self.layer._ensure_state(b).status()["tracking_stopped_for_move"])

    def test_case13_after_an_absolute_move_tracking_resumes_as_after_a_pause(self) -> None:
        b = self._backend(np.eye(4))
        self._run(b, 4.0, face=(40.0, 0.0))
        heads, _ = self._absolute_goto(b, _pose(pitch_deg=10.0), face=(40.0, 0.0))
        after = self._run(b, 4.0, face=(40.0, 0.0))
        self.assertFalse(self.layer._ensure_state(b).status()["tracking_stopped_for_move"])
        # Stock, without the layer: the app pauses tracking, plays the same
        # move, then resumes. The layer must give exactly the same head.
        self.layer.revert()
        stock = self._backend(np.eye(4))
        warm = self._run(stock, 4.0, face=(40.0, 0.0))
        stock.target_head_pose = warm[-1]  # an app pauses where the head is
        with stock._tracking_lock:
            stock._tracking_requested_weight = 0.0
            stock.clear_tracking_aim()
        stock_heads, _ = self._absolute_goto(stock, _pose(pitch_deg=10.0), face=None)
        with stock._tracking_lock:
            stock._tracking_requested_weight = 1.0
        stock_after = self._run(stock, 4.0, face=(40.0, 0.0))
        for a, c in zip(heads + after, stock_heads + stock_after):
            np.testing.assert_allclose(a, c, atol=1e-9)

    def test_case15_scripted_moves_and_motors_off_cancel_the_lease(self) -> None:
        b = self._tracked()
        self._lease(b)
        b._media_server = None
        b._quiesce_aim_sources()
        self.assertIsNone(self.layer._ensure_state(b).lease_until)
        b2 = self._tracked()
        self._lease(b2)
        b2.mode = "disabled"
        self._tick(b2)
        self.assertIsNone(self.layer._ensure_state(b2).lease_until)

    def test_case16_17_routes(self) -> None:
        from fastapi import APIRouter, FastAPI
        from fastapi.testclient import TestClient

        self.layer.revert()
        router = APIRouter()
        self.layer._apply_to(self.Backend, self.abstract, self.interpolation, router)
        b = self._backend()
        app = FastAPI()
        app.include_router(router)
        app.state.daemon = mock.Mock(backend=b)
        client = TestClient(app)
        base = self.layer.ROUTE_PREFIX
        ok = client.post(base + "/settings", json={"frame": "centred", "search_s": 1.5, "lease_s": 0.3})
        self.assertEqual(ok.status_code, 200, ok.text)
        self.assertEqual((ok.json()["search_s"], ok.json()["lease_s"]), (1.5, 0.3))
        for bad in ({}, {"search_s": 11}, {"lease_s": 0.0}, {"lease_s": True}, {"other": 1}, {"frame": "x"}):
            self.assertEqual(client.post(base + "/settings", json=bad).status_code, 422, bad)
        status = client.post(base + "/control").json()
        self.assertEqual(status["lease_remaining_s"], 0.3)
        self._tick(b)
        status = client.get(base + "/status").json()
        self.assertEqual((status["move_in_progress"], status["move_reason"]), (True, "lease"))


    # ------------------------------------------------ step 4: command fields

    def _server(self, b: object) -> object:
        commands = importlib.import_module("reachy_mini.daemon.commands")
        server = object.__new__(commands.CommandServer)
        server.backend = b
        server.logger = mock.Mock()
        return server

    def _send(self, server: object, message: dict, door: str = "ws") -> list[dict]:
        """One message through a door: Pollen's reader, then Pollen's command processing."""
        import json

        commands = importlib.import_module("reachy_mini.daemon.commands")
        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        raw = json.dumps(message)
        reader = ws_server.message_adapter if door == "ws" else commands.command_adapter
        cmd = reader.validate_json(raw)
        replies: list[dict] = []
        commands.CommandServer.process_command(server, cmd, send_response=replies.append)
        return replies

    @staticmethod
    def _head(yaw_deg: float = 0.0) -> dict:
        return {"type": "set_target", "head": _pose(yaw_deg, 0.0).flatten().tolist()}

    def _state(self, b: object) -> object:
        return self.layer._ensure_state(b)

    def test_step4_case1_3_frame_per_command_then_back_to_default(self) -> None:
        b = self._backend()
        server = self._server(b)
        self._send(server, self._head())
        self.assertEqual(self._state(b).frame, "absolute")
        self._send(server, {**self._head(), "frame": "towards"})
        self.assertEqual(self._state(b).frame, "towards")
        self.assertEqual(self._state(b).flags["frame_applied"], 1)
        self._send(server, self._head())
        self.assertEqual(self._state(b).frame, "absolute")
        self.assertEqual(self._state(b).flags["back_to_default"], 1)

    def test_step4_case1_unmarked_commands_change_nothing(self) -> None:
        b = self._backend()
        server = self._server(b)
        for _ in range(5):
            self._send(server, self._head(10.0))
        self.assertEqual(self._state(b).flags, {name: 0 for name in self.layer.FLAG_COUNTERS})
        np.testing.assert_allclose(b.target_head_pose, _pose(10.0, 0.0))

    def test_step4_case4_default_frame_and_one_absolute_command(self) -> None:
        b = self._backend()
        server = self._server(b)
        state = self._state(b)
        with state.lock:
            state.default_frame = state.frame = "towards"
        self._send(server, {**self._head(), "frame": "absolute"})
        self.assertEqual(state.frame, "absolute")
        self._send(server, self._head())
        self.assertEqual(state.frame, "towards")

    def test_step4_case5_toolkit_goto_task(self) -> None:
        import asyncio
        import json
        import uuid
        from datetime import datetime

        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        b = self._backend()
        seen: list[str] = []

        async def goto_target(**kwargs: object) -> None:
            seen.append(self._state(b).frame)

        b.goto_target = goto_target
        ws = object.__new__(ws_server.WSServer)
        ws.backend = b
        ws.commands = self._server(b)
        ws._broadcast = lambda message: None
        raw = json.dumps({
            "type": "task", "uuid": str(uuid.uuid4()), "timestamp": datetime.now().isoformat(),
            "frame": "centred",
            "req": {"head": _pose(5.0, 0.0).flatten().tolist(), "antennas": None, "duration": 0.5,
                    "method": "minjerk", "body_yaw": None},
        })
        msg = ws_server.message_adapter.validate_json(raw)

        async def run() -> None:
            await ws_server.WSServer._handle_task_request(ws, msg)
            await asyncio.sleep(0)

        asyncio.run(run())
        self.assertEqual(seen, ["centred"])

    def test_step4_case6_goto_command(self) -> None:
        import asyncio

        b = self._backend()
        server = self._server(b)
        seen: list[str] = []

        async def goto_target(*args: object, **kwargs: object) -> None:
            seen.append(self._state(b).frame)

        b.goto_target = goto_target
        message = {"type": "goto_target", "head": _pose(5.0, 0.0).flatten().tolist(), "frame": "centred"}

        async def run() -> list[dict]:
            replies = self._send(server, message)
            for _ in range(5):
                await asyncio.sleep(0)
            return replies

        asyncio.run(run())
        self.assertEqual(seen, ["centred"])

    def test_step4_case7_in_control_renews_and_lapses(self) -> None:
        b = self._backend()
        server = self._server(b)
        for _ in range(3):
            self._send(server, {"type": "set_antennas", "antennas": [0.0, 0.0], "in_control": True})
            self._tick(b)
            status = self._state(b).status()
            self.assertEqual((status["move_in_progress"], status["move_reason"]), (True, "lease"))
        self._run(b, 0.6)
        self.assertFalse(self._state(b).status()["move_in_progress"])
        self.assertEqual(self._state(b).flags["in_control"], 3)

    def test_step4_case8_ignored_while_a_timed_move_runs(self) -> None:
        b = self._backend()
        server = self._server(b)
        b._active_move_depth = 1
        self._send(server, {**self._head(), "frame": "towards", "in_control": True})
        state = self._state(b)
        self.assertEqual((state.frame, state.lease_until), ("absolute", None))
        self.assertEqual(state.flags["move_running"], 1)

    def test_step4_case9_invalid_values(self) -> None:
        b = self._backend()
        server = self._server(b)
        replies = self._send(server, {**self._head(), "frame": "sideways", "in_control": "yes"})
        state = self._state(b)
        self.assertEqual((state.frame, state.lease_until), ("absolute", None))
        self.assertEqual(state.flags["invalid"], 2)
        self.assertEqual(replies, [{"status": "ok", "command": "set_target"}])

    def test_step4_case10_motors_off(self) -> None:
        b = self._backend()
        b.mode = "disabled"
        server = self._server(b)
        self._send(server, {**self._head(), "frame": "towards"})
        self.assertEqual(self._state(b).frame, "absolute")
        self.assertEqual(self._state(b).flags["motors_off"], 1)

    def test_step4_case11_rejected_message_applies_nothing(self) -> None:
        import json

        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        b = self._backend()
        server = self._server(b)
        with self.assertRaises(Exception):
            ws_server.message_adapter.validate_json(json.dumps({"type": "set_target", "frame": "towards"}))
        self._send(server, self._head())  # a later valid unmarked command
        self.assertEqual(self._state(b).frame, "absolute")
        self.assertEqual(self._state(b).flags["frame_applied"], 0)

    def test_step4_case11b_fields_stay_with_their_own_message(self) -> None:
        """Fields read from one message never apply to another command."""
        import json

        commands = importlib.import_module("reachy_mini.daemon.commands")
        b = self._backend()
        server = self._server(b)
        commands.command_adapter.validate_json(json.dumps({**self._head(), "frame": "towards"}))
        other = commands.command_adapter._inner.validate_json(json.dumps(self._head()))
        commands.CommandServer.process_command(server, other, send_response=lambda r: None)
        self.assertEqual(self._state(b).frame, "absolute")
        self.assertEqual(self._state(b).flags["frame_applied"], 0)

    def test_step4_case12_webrtc_door(self) -> None:
        b = self._backend()
        server = self._server(b)
        self._send(server, {**self._head(), "frame": "towards", "in_control": True}, door="webrtc")
        state = self._state(b)
        self.assertEqual(state.frame, "towards")
        self.assertIsNotNone(state.lease_until)

    def test_step4_case13_fields_on_other_commands(self) -> None:
        b = self._backend()
        server = self._server(b)
        self._send(server, {"type": "set_antennas", "antennas": [0.0, 0.0], "frame": "towards"})
        state = self._state(b)
        self.assertEqual(state.frame, "absolute")
        self.assertEqual(state.flags["not_applicable"], 1)
        self.layer.apply_command_fields(b, "goto_sleep", False, {"in_control": True}, streamed=False)
        self.assertIsNone(state.lease_until)
        self.assertEqual(state.flags["not_applicable"], 2)

    def test_step4_case14_pollen_reads_the_same_command(self) -> None:
        import json

        commands = importlib.import_module("reachy_mini.daemon.commands")
        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        for reader in (ws_server.message_adapter, commands.command_adapter):
            plain = reader.validate_json(json.dumps(self._head(7.0)))
            marked = reader.validate_json(json.dumps({**self._head(7.0), "frame": "towards", "in_control": True}))
            self.assertEqual(plain, marked)
            self.assertIs(type(reader), self.layer._FieldReader)

    def test_step4_case15_speed_of_unmarked_messages(self) -> None:
        import json
        import timeit

        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        raw = json.dumps(self._head(3.0))
        stock = self.layer._ORIGINAL[(ws_server, "message_adapter")]
        n = 2000
        base = min(timeit.repeat(lambda: stock.validate_json(raw), number=n, repeat=5)) / n
        layer = min(timeit.repeat(lambda: ws_server.message_adapter.validate_json(raw), number=n, repeat=5)) / n
        print(f"\n  reader: stock {base * 1e6:.2f} us, with layer {layer * 1e6:.2f} us", flush=True)
        self.assertLess(layer - base, 1e-6)

    def test_step4_case16_unknown_entry_points_refused(self) -> None:
        commands = importlib.import_module("reachy_mini.daemon.commands")
        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        self.layer.revert()

        class ChangedWS(ws_server.WSServer):
            async def _recv_loop(self, websocket):  # type: ignore[override]
                raw = await websocket.receive_text()
                return parse(raw)  # noqa: F821

        changed = types.SimpleNamespace(WSServer=ChangedWS, message_adapter=ws_server.message_adapter)
        with self.assertRaises(RuntimeError):
            self.layer._apply_to(self.Backend, self.abstract, self.interpolation, None,
                                 entry_points=(changed, commands))
        self.assertIs(commands.CommandServer.__dict__["process_command"].__name__, "process_command")
        self.assertFalse(hasattr(commands.CommandServer.process_command, self.layer._MARKER))

    def test_step4_case17_revert_restores_pollen(self) -> None:
        commands = importlib.import_module("reachy_mini.daemon.commands")
        ws_server = importlib.import_module("reachy_mini.daemon.ws_server")
        self.layer.revert()
        self.assertIsNot(type(ws_server.message_adapter), self.layer._FieldReader)
        self.assertIsNot(type(commands.command_adapter), self.layer._FieldReader)
        self.assertFalse(hasattr(commands.CommandServer.process_command, self.layer._MARKER))
        self.assertFalse(hasattr(ws_server.WSServer._handle_task_request, self.layer._MARKER))

    def test_step4_settings_route_sets_the_default(self) -> None:
        from fastapi import APIRouter, FastAPI
        from fastapi.testclient import TestClient

        self.layer.revert()
        router = APIRouter()
        self.layer._apply_to(self.Backend, self.abstract, self.interpolation, router)
        b = self._backend()
        app = FastAPI()
        app.include_router(router)
        app.state.daemon = mock.Mock(backend=b)
        client = TestClient(app)
        status = client.post(self.layer.ROUTE_PREFIX + "/settings", json={"frame": "towards"}).json()
        self.assertEqual((status["frame"], status["default_frame"]), ("towards", "towards"))
        self.assertIn("command_fields", status)


def main() -> int:
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        return 0 if unittest.main(exit=False).result.wasSuccessful() else 1
    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== aim-frames on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)))
        status |= subprocess.run([sys.executable, __file__], env=env).returncode
    return status


if __name__ == "__main__":
    sys.exit(main())
