"""face-loss-return on the REAL stock ``step_head_tracking`` of each supported daemon.

Run directly: ``python tests/test_face_loss_return_stock.py`` (exports each
daemon version from ``upstream/reachy_mini`` into ``tests/.daemon_src`` and
runs once per version). Only the hardware is faked: the stock tracking step,
``clear_tracking_aim``, ``set_tracking_face`` and ``look_at_image_pose`` are
the real daemon code.

Measured: the head target the daemon would hand to IK on every 50 Hz tick,
``interpolate(app pose, aim, weight)``, so the turning speed checked is the
one the motors are asked for, through the face-loss return and, from 1.16.0,
the hand-back to the app's own pose.
"""

from __future__ import annotations

import importlib
import inspect
import math
import os
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "face_loss_return"
UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
DAEMON_REFS = {"1.15.1": "v1.15.1", "1.16.0": "v1.16.0"}
sys.path.insert(0, str(LAYER))

TICK_S = 0.02  # the robot's 50 Hz control loop
ALPHA = 0.25  # follow speed set by face-tracking-tuning on the robot
CAP_DEG_PER_TICK = 40.0 * TICK_S
TOLERANCE_DEG = 0.05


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


def _pose(yaw_deg: float = 0.0, pitch_deg: float = 0.0) -> np.ndarray:
    a, b = math.radians(yaw_deg), math.radians(pitch_deg)
    rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[math.cos(b), 0.0, math.sin(b)], [0.0, 1.0, 0.0], [-math.sin(b), 0.0, math.cos(b)]])
    p = np.eye(4)
    p[:3, :3] = rz @ ry
    return p


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    relative = a[:3, :3].T @ b[:3, :3]
    return math.degrees(math.acos(float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))))


class Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


@unittest.skipUnless(os.environ.get("REACHY_MINI_UPSTREAM_SRC"), "run via the version loop")
class StockSequenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        sys.path.insert(0, os.environ["REACHY_MINI_UPSTREAM_SRC"])
        cls.abstract = importlib.import_module("reachy_mini.daemon.backend.abstract")
        cls.interp = importlib.import_module("reachy_mini.utils.interpolation")
        base = cls.abstract.Backend
        abstract_methods = getattr(base, "__abstractmethods__", ())
        cls.Backend = type(
            "TestBackend", (base,), {name: (lambda *a, **k: None) for name in abstract_methods}
        )
        cls.hands_back = "self._tracking_weight *=" in inspect.getsource(base.step_head_tracking)

    def setUp(self) -> None:
        import face_loss_return as layer

        self.layer = importlib.reload(layer)
        self.layer._apply_to_class(self.Backend)
        self.addCleanup(self.layer.revert)
        self.clock = Clock()
        patcher = mock.patch("time.monotonic", self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)

    def _backend(self, app_pose: np.ndarray, head_yaw_deg: float) -> object:
        b = object.__new__(self.Backend)
        b.logger = mock.Mock()
        b._tracking_lock = threading.Lock()
        b._tracking_enabled = True
        b._tracking_requested_weight = 1.0
        b._tracking_weight = 1.0
        b._tracking_alpha = ALPHA
        b._tracking_lost_timeout = 2.0
        b._tracker = None  # no new observations: the face stays lost
        b._face_target = self.abstract.FaceTarget()
        b.T_head_cam = self.abstract.default_head_to_camera_transform()
        b.target_head_pose = app_pose
        b.ik_required = False
        # Tracking a face to the side; last seen now.
        b._tracking_aim = _pose(head_yaw_deg)
        b._tracking_target_pose = _pose(head_yaw_deg)
        b._last_face_seen = self.clock.now
        b.get_current_head_pose = lambda: self._head(b)
        return b

    def _head(self, b: object) -> np.ndarray:
        """The pose the stock IK would be given (``update_target_head_joints_from_ik``)."""
        pose = b.target_head_pose if b.target_head_pose is not None else np.eye(4)
        if b._tracking_aim is not None and b._tracking_weight > 0.0:
            pose = self.interp.linear_pose_interpolation(
                pose, b._tracking_aim, min(max(b._tracking_weight, 0.0), 1.0)
            )
        return pose

    def _run(self, b: object, seconds: float) -> tuple[list[float], list[np.ndarray]]:
        """Tick at 50 Hz; return the head turn of each tick and the head poses."""
        steps, heads = [], [self._head(b)]
        for _ in range(round(seconds / TICK_S)):
            self.clock.now += TICK_S
            self.Backend.step_head_tracking(b)
            heads.append(self._head(b))
            steps.append(_angle_deg(heads[-2], heads[-1]))
        return steps, heads

    def test_return_and_hand_back_never_exceed_the_cap(self) -> None:
        app = _pose(yaw_deg=-60.0)  # an app holds the head 60 deg to the other side
        b = self._backend(app, head_yaw_deg=30.0)
        steps, heads = self._run(b, 12.0)
        self.assertLessEqual(max(steps), CAP_DEG_PER_TICK + TOLERANCE_DEG)
        if self.hands_back:
            # 30 deg back to the front, then 60 deg to the app pose, all at <= 40 deg/s.
            self.assertIsNone(b._tracking_aim, "the stock hand-back should finish with a clear")
            self.assertLess(_angle_deg(heads[-1], app), 0.1)
            self.assertGreater(sum(steps), 89.0)
            moving = sum(1 for s in steps if s > 1e-6) * TICK_S
            self.assertGreaterEqual(moving, 90.0 / 40.0 - 0.1)
        else:
            # 1.15.1: no hand-back; the head stays at the front under full weight.
            self.assertEqual(b._tracking_weight, 1.0)
            self.assertLess(_angle_deg(heads[-1], np.eye(4)), 0.1)

    def test_hand_back_was_uncapped_without_the_layer(self) -> None:
        """Guards the test itself: stock 1.16.0 really is faster than the cap."""
        if not self.hands_back:
            self.skipTest("no hand-back in this daemon")
        self.layer.revert()
        b = self._backend(_pose(yaw_deg=-60.0), head_yaw_deg=0.0)
        steps, _ = self._run(b, 4.0)
        self.assertGreater(max(steps), 3 * CAP_DEG_PER_TICK)

    def test_app_pose_at_the_front_hands_back_at_stock_pace(self) -> None:
        b = self._backend(np.eye(4), head_yaw_deg=30.0)
        steps, heads = self._run(b, 6.0)
        self.assertLessEqual(max(steps), CAP_DEG_PER_TICK + TOLERANCE_DEG)
        self.assertLess(_angle_deg(heads[-1], np.eye(4)), 0.1)
        if self.hands_back:
            self.assertIsNone(b._tracking_aim)

    def test_face_found_again_during_hand_back_is_stock_tracking(self) -> None:
        if not self.hands_back:
            self.skipTest("no hand-back in this daemon")
        b = self._backend(_pose(yaw_deg=-60.0), head_yaw_deg=0.0)
        self._run(b, 2.0 + 0.4)  # timeout, then partway through the hand-back
        self.assertTrue(b.face_loss_hand_back_active)
        self.assertLess(b._tracking_weight, 1.0)
        k = np.array([[500.0, 0.0, 319.5], [0.0, 500.0, 239.5], [0.0, 0.0, 1.0]])
        b.set_tracking_face((0.0, 0.0), 0.0, 640, 480, k, np.zeros(5), self.clock.now)
        b._last_face_seen = self.clock.now
        self.assertEqual(b._tracking_weight, 1.0)  # stock reacquisition, untouched
        self._run(b, 0.1)
        self.assertFalse(b.face_loss_hand_back_active)
        self.assertFalse(b.face_loss_return_active)

    def test_paused_tracking_is_left_to_stock(self) -> None:
        b = self._backend(_pose(yaw_deg=-60.0), head_yaw_deg=30.0)
        b._tracking_requested_weight = 0.0
        before = b._tracking_weight
        self._run(b, 3.0)
        self.assertEqual(b._tracking_weight, before)
        self.assertFalse(getattr(b, "face_loss_hand_back_active", False))


def main() -> int:
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        return 0 if unittest.main(exit=False).result.wasSuccessful() else 1
    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== face-loss-return on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)))
        status |= subprocess.run([sys.executable, __file__], env=env).returncode
    return status


if __name__ == "__main__":
    sys.exit(main())
