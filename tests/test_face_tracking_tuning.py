"""Face tracking tuning: the hook on the real stock methods of 1.15.1, 1.16.0 and #1619.

Run directly: ``python tests/test_face_tracking_tuning.py`` (exports both
daemon sources like the body-catch-up tests).
"""

from __future__ import annotations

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
LAYER = ROOT / "layers" / "face_tracking_tuning"
UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
DAEMON_REFS = {"1.15.1": "v1.15.1", "1.16.0": "v1.16.0", "pr1619": "957a6ff27d"}
sys.path.insert(0, str(LAYER))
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
        import face_tracking_tuning as layer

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

    def client(self) -> object:
        from fastapi import FastAPI
        from fastapi.testclient import TestClient

        app = FastAPI()
        app.state.daemon = types.SimpleNamespace(backend=self.b)
        app.include_router(self.router)
        client = TestClient(app)
        self.client = client
        return client

    # ---- tests

    def speed_attr(self) -> str:
        return "_tracking_alpha" if self.layer._ADAPTER["name"] == "pose" else "_tracking_p"

    def test_defaults_9_degrees_and_0_25(self) -> None:
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 9.0)
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 10.0
        self.tick(0.1)
        self.assertEqual(getattr(self.b, self.speed_attr()), 0.25)

    def test_settings_are_live_and_a_rejected_request_changes_nothing(self) -> None:
        client = self.client()
        route = self.layer.ROUTE_PREFIX + "/settings"
        status = client.post(route, json={"pitch_trim_deg": 5, "follow_speed": 0.3}).json()
        self.assertEqual(status["settings"], {"pitch_trim_deg": 5.0, "follow_speed": 0.3})
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 5.0)
        self.assertEqual(getattr(self.b, self.speed_attr()), 0.3)
        for bad in ({"pitch_trim_deg": 30}, {"follow_speed": 0.9}, {"pitch_trim_deg": 5, "follow_speed": "x"},
                    {"body_delay_s": 1}):
            self.assertEqual(client.post(route, json=bad).status_code, 422, bad)
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 5.0)
        self.assertEqual(getattr(self.b, self.speed_attr()), 0.3)

    def test_revert_restores_pollens_values(self) -> None:
        self.layer.revert()
        self.assertAlmostEqual(math.degrees(self.abstract._TRACKING_PITCH_TRIM_RAD), 15.0)
        self.layer._apply_to(self.Backend, self.abstract, self.router)

    def test_runs_together_with_body_catch_up(self) -> None:
        sys.path.insert(0, str(ROOT / "layers" / "body_catch_up"))
        bcu = importlib.import_module("body_catch_up")
        bcu._apply_to(self.Backend, self.abstract, self.router)
        self.addCleanup(bcu.revert)
        self.start_tracking()
        self.b.tracker.person_yaw_deg = 25.0
        self.tick(5.0)
        _, body = self.last()
        self.assertAlmostEqual(math.degrees(body), 25.0, delta=1.5)
        self.assertEqual(getattr(self.b, self.speed_attr()), 0.25)
        step = self.Backend.step_head_tracking
        self.assertEqual(getattr(step, self.layer._MARKER), self.layer.VERSION)
        self.assertEqual(getattr(step, bcu._MARKER), bcu.VERSION)


def main() -> int:
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        return 0 if unittest.main(exit=False).result.wasSuccessful() else 1
    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== hook on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)))
        status |= subprocess.run([sys.executable, __file__, "HookTest"], env=env).returncode
    return status


if __name__ == "__main__":
    sys.exit(main())
