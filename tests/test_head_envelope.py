"""head-envelope on the REAL analytical kinematics and IK entry of each supported daemon.

Run directly: ``python tests/test_head_envelope.py`` (exports each daemon version
from ``upstream/reachy_mini`` into ``tests/.daemon_src`` and runs once per
version). Nothing is faked except the hardware around
``update_target_head_joints_from_ik``. One test per case of
``layers/head_envelope/PLAN.md``.
"""

from __future__ import annotations

import glob
import importlib
import json
import math
import os
import subprocess
import sys
import tempfile
import time
import types
import unittest
from unittest import mock
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LAYER = ROOT / "layers" / "head_envelope"
UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
DAEMON_REFS = {"1.16.0": "v1.16.0", "main-2026-12-08": "c0fa275a64"}
HUB = Path(os.path.expanduser("~/.cache/huggingface/hub"))
sys.path.insert(0, str(LAYER))

HAIR = None  # set from the layer's precision in setUpClass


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


def _library(name: str) -> list[Path]:
    base = HUB / f"datasets--pollen-robotics--reachy-mini-{name}-library"
    ref = base / "refs" / "main"
    if not ref.is_file():
        return []
    return sorted(Path(p) for p in glob.glob(str(base / "snapshots" / ref.read_text().strip() / "*.json")))


def _frames(path: Path) -> list[tuple[np.ndarray, float]]:
    data = json.loads(path.read_text())
    out = []
    for frame in data.get("set_target_data", []):
        out.append((np.array(frame["head"], dtype=float).reshape(4, 4), float(frame.get("body_yaw") or 0.0)))
    return out


@unittest.skipUnless(os.environ.get("REACHY_MINI_UPSTREAM_SRC"), "run via the version loop")
class HeadEnvelope(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        sys.path.insert(0, os.environ["REACHY_MINI_UPSTREAM_SRC"])
        cls.layer = importlib.import_module("head_envelope")
        from reachy_mini.daemon.backend import abstract
        from reachy_mini.kinematics import analytical_kinematics
        from reachy_mini.utils import create_head_pose

        cls.abstract = abstract
        cls.AK = analytical_kinematics.AnalyticalKinematics
        cls.create_head_pose = staticmethod(create_head_pose)
        cls.stock_ik = staticmethod(cls.AK.__dict__["ik"])
        cls.paths = cls.layer._package_paths()
        global HAIR
        HAIR = cls.layer.PRECISION + 1.0 / 1024  # a little more than the search precision

    def setUp(self) -> None:
        self.layer.revert()
        from fastapi import APIRouter

        self.router = APIRouter()
        self.layer._apply_to(self.AK, self.abstract, self.router, *self.paths)
        self.k = self.AK()

    def tearDown(self) -> None:
        self.layer.revert()

    # helpers ---------------------------------------------------------------

    def pose(self, **kw: float) -> np.ndarray:
        return self.create_head_pose(degrees=True, mm=True, **kw)

    def ok(self, joints) -> bool:
        """The tests' own referee (numpy, independent of the layer's fast check)."""
        ranges = self.layer.load_ranges(*self.paths) if not hasattr(self, "_ranges") else self._ranges
        self._ranges = ranges
        stewart = np.asarray(joints, dtype=float)[1:]
        return bool(not np.any(np.isnan(stewart))
                    and np.all(stewart >= ranges["low"]) and np.all(stewart <= ranges["high"]))

    def stock(self, pose: np.ndarray, body_yaw: float = 0.0) -> np.ndarray:
        return self.stock_ik(self.k, pose, body_yaw)

    def stock_reachable(self, pose: np.ndarray, body_yaw: float = 0.0) -> bool:
        return self.ok(self.stock(pose, body_yaw))

    def correct(self, pose: np.ndarray, body_yaw: float = 0.0):
        """Run the layer; return (joints, step, kept, played pose). Both searches start cold."""
        self.layer._HINTS.clear()
        joints = self.k.ik(pose, body_yaw=body_yaw)
        self.layer._HINTS.clear()
        found = self.layer.closest_reachable(
            pose, lambda p: self.stock_ik(self.k, p, body_yaw), self.k.automatic_body_yaw, body_yaw
        )
        self.assertIsNotNone(found)
        step, kept, expected_joints, played = found
        np.testing.assert_array_equal(joints, expected_joints)
        self.assertTrue(self.ok(joints))
        np.testing.assert_array_equal(joints, self.stock(played, body_yaw))
        return joints, step, kept, played

    def assert_edge(self, make, kept: float, body_yaw: float = 0.0) -> None:
        """Case 9: a hair more is out of reach (the kept fraction is maximal)."""
        if kept + HAIR < 1.0:
            self.assertFalse(self.stock_reachable(make(kept + HAIR), body_yaw), "not the closest")

    def tilt_of(self, rotation: np.ndarray) -> np.ndarray:
        turn = self.layer.turn_of(rotation)
        return self.layer._log_map(self.layer._rz(-turn) @ rotation)

    # cases -----------------------------------------------------------------

    def test_case01_reachable_positions_identical(self) -> None:
        for p in (np.eye(4), self.pose(roll=20), self.pose(pitch=20), self.pose(yaw=40), self.pose(z=-10, pitch=-15)):
            self.assertTrue(self.stock_reachable(p))
            np.testing.assert_array_equal(self.k.ik(p, body_yaw=0.0), self.stock(p))
        self.assertEqual(self.layer.status()["corrected"], 0)

    def test_case02_pollen_libraries(self) -> None:
        files = _library("dances") + _library("emotions")
        if not files:
            self.skipTest("Pollen's libraries are not in the Hugging Face cache")
        same = fixed = 0
        for path in files:
            for pose, body_yaw in _frames(path)[::2]:
                ours = self.k.ik(pose, body_yaw=body_yaw)
                theirs = self.stock(pose, body_yaw)
                if self.ok(theirs):
                    np.testing.assert_array_equal(ours, theirs, err_msg=path.name)
                    same += 1
                else:
                    self.assertTrue(self.ok(ours), path.name)
                    fixed += 1
        self.assertGreater(same, 1000)
        self.assertGreater(fixed, 100)  # 34 emotions leave the zone today

    def test_case03_too_high(self) -> None:
        request = self.pose(z=30)
        self.assertFalse(self.stock_reachable(request))
        _, step, kept, played = self.correct(request)
        self.assertEqual(step, "offsets")
        np.testing.assert_array_equal(played[:3, :3], request[:3, :3])
        np.testing.assert_allclose(played[:3, 3], request[:3, 3] * kept)
        self.assertGreater(kept, 0.3)

        def make(s: float) -> np.ndarray:
            p = request.copy()
            p[:3, 3] *= s
            return p

        self.assert_edge(make, kept)

    def test_case04_raised_with_tilt_and_turn(self) -> None:
        requests = []
        for path in _library("emotions"):
            if path.stem == "cheerful1":
                requests = [(p, b) for p, b in _frames(path) if not self.stock_reachable(p, b)][::10]
        if not requests:
            requests = [(self.pose(z=20, roll=27, yaw=30, pitch=-5), 0.0)]
        for request, body_yaw in requests:
            self.assertFalse(self.stock_reachable(request, body_yaw))
            _, step, _, played = self.correct(request, body_yaw)
            self.assertEqual(step, "offsets")
            np.testing.assert_allclose(played[:3, :3], request[:3, :3], atol=1e-12)

    def test_case05_tilt_beyond(self) -> None:
        request = self.pose(pitch=60)
        self.assertFalse(self.stock_reachable(request))
        _, step, kept, played = self.correct(request)
        self.assertEqual(step, "tilt")
        self.assertAlmostEqual(self.layer.turn_of(played[:3, :3]), 0.0, places=9)
        asked, got = self.tilt_of(request[:3, :3]), self.tilt_of(played[:3, :3])
        np.testing.assert_allclose(got / np.linalg.norm(got), asked / np.linalg.norm(asked), atol=1e-9)
        self.assertTrue(45.0 < math.degrees(np.linalg.norm(got)) < 50.0)
        self.assert_edge(lambda s: self.pose(pitch=60 * s), kept)

    def test_case06_tilt_and_turn_beyond(self) -> None:
        request = self.pose(pitch=40, yaw=60)
        self.assertFalse(self.stock_reachable(request))
        _, step, _, played = self.correct(request)
        self.assertEqual(step, "tilt")
        self.assertAlmostEqual(
            self.layer.turn_of(played[:3, :3]), self.layer.turn_of(request[:3, :3]), places=9
        )
        self.assertLess(np.linalg.norm(self.tilt_of(played[:3, :3])), np.linalg.norm(self.tilt_of(request[:3, :3])))

    def test_case07_turn_with_body_fixed(self) -> None:
        self.k.automatic_body_yaw = False
        request = self.pose(yaw=150)
        self.assertFalse(self.stock_reachable(request))
        _, step, kept, played = self.correct(request)
        self.assertEqual(step, "turn")
        turn = math.degrees(self.layer.turn_of(played[:3, :3]))
        self.assertTrue(95.0 < turn < 110.0, turn)
        self.assert_edge(lambda s: self.pose(yaw=150 * s), kept)
        # Body turned 40 deg: the turn comes back towards the body, not the front.
        body = math.radians(40.0)
        request = self.pose(yaw=-170)
        self.assertFalse(self.stock_reachable(request, body))
        _, step, kept, played = self.correct(request, body)
        self.assertEqual(step, "turn")
        relative = math.degrees(self.layer._wrap(self.layer.turn_of(played[:3, :3]) - body))
        self.assertTrue(95.0 < relative < 110.0, relative)  # -170 seen from +40 is +150 (short way)

    def test_case08_nonsense(self) -> None:
        for request in (self.pose(x=1000), self.pose(z=-1000, roll=170), self.pose(y=500, pitch=-120, yaw=90)):
            joints = self.k.ik(request, body_yaw=0.0)
            self.assertTrue(self.ok(joints))
        self.assertEqual(self.layer.status()["unresolved"], 0)

    def test_case08b_nothing_reachable_keeps_stock(self) -> None:
        """If no position can be found, the stock result is returned (stock IK error path)."""
        calls = []

        def broken(kin, pose, body_yaw=0.0, *args, **kwargs):  # noqa: ANN001
            calls.append(np.full(7, np.nan))  # a new answer each call
            return calls[-1]

        wrapped = self.layer._wrap_ik(broken)
        result = wrapped(self.k, self.pose(z=30), 0.0)
        self.assertIs(result, calls[0])  # the answer to the request itself
        self.assertEqual(self.layer.status()["unresolved"], 1)
        self.assertGreater(len(calls), 1)

    def test_case09_closest_everywhere(self) -> None:
        rng = np.random.default_rng(7)
        checked = 0
        for _ in range(300):
            kw = dict(x=rng.uniform(-30, 30), y=rng.uniform(-30, 30), z=rng.uniform(-40, 40),
                      roll=rng.uniform(-50, 50), pitch=rng.uniform(-60, 60), yaw=rng.uniform(-90, 90))
            request = self.pose(**kw)
            if self.stock_reachable(request):
                continue
            _, step, kept, played = self.correct(request)
            if step == "offsets":
                def make(s: float, r: np.ndarray = request) -> np.ndarray:
                    p = r.copy()
                    p[:3, 3] *= s
                    return p
            else:
                turn = self.layer.turn_of(request[:3, :3])
                tilt = self.tilt_of(request[:3, :3])

                def make(s: float, turn: float = turn, tilt: np.ndarray = tilt) -> np.ndarray:
                    p = np.eye(4)
                    p[:3, :3] = self.layer._rz(turn) @ self.layer._rodrigues(tilt * s)
                    return p
            self.assert_edge(make, kept)
            checked += 1
        self.assertGreater(checked, 50)

    def test_case10_continuity(self) -> None:
        previous = None
        for z in np.arange(0.0, 40.01, 0.2):
            joints = self.k.ik(self.pose(z=z, roll=20), body_yaw=0.0)
            self.assertTrue(self.ok(joints))
            if previous is not None:
                self.assertLess(np.max(np.abs(np.degrees(joints - previous))), 1.0, f"jump at z={z}")
            previous = joints

    def _fake_backend(self) -> types.SimpleNamespace:
        return types.SimpleNamespace(
            head_kinematics=self.k, target_head_pose=None, target_body_yaw=0.0,
            _tracking_aim=None, _tracking_weight=0.0, _speech_offsets=(0.0,) * 6,
            target_head_joint_positions=None,
        )

    def test_case11_through_daemon_code(self) -> None:
        backend = self._fake_backend()
        update = self.abstract.Backend.update_target_head_joints_from_ik
        update(backend, self.pose(z=30, roll=25), 0.0)
        self.assertTrue(self.ok(backend.target_head_joint_positions))
        update(backend, self.pose(roll=20), 0.0)
        np.testing.assert_array_equal(backend.target_head_joint_positions, self.stock(self.pose(roll=20)))
        self.layer.revert()
        with self.assertRaises(ValueError):  # the premise: stock refuses it
            update(backend, self.pose(z=30, roll=25), 0.0)

    def test_case12_speech_wobble_composed(self) -> None:
        backend = self._fake_backend()
        backend._speech_offsets = (0.0, 0.0, 0.025, 0.0, 0.0, 0.0)
        move = self.pose(z=10, roll=10)
        self.assertTrue(self.stock_reachable(move))
        self.abstract.Backend.update_target_head_joints_from_ik(backend, move, 0.0)
        self.assertTrue(self.ok(backend.target_head_joint_positions))
        self.assertEqual(self.layer.status()["corrected"], 1)

    def test_case13_speed(self) -> None:
        poses = [self.pose(pitch=10 * math.sin(i / 7), yaw=30 * math.cos(i / 11), z=3) for i in range(3000)]

        def timed(fn) -> float:
            best = math.inf
            for _ in range(3):
                start = time.perf_counter()
                for p in poses:
                    fn(p)
                best = min(best, (time.perf_counter() - start) / len(poses))
            return best * 1e6

        stock_us = timed(lambda p: self.stock_ik(self.k, p, 0.0))
        ours_us = timed(lambda p: self.k.ik(p, body_yaw=0.0))
        far = [self.pose(z=20, roll=25 + i % 5, yaw=i % 30) for i in range(300)]
        start = time.perf_counter()
        for p in far:
            self.k.ik(p, body_yaw=0.0)
        correction_us = (time.perf_counter() - start) / len(far) * 1e6
        print(f"\n  speed: stock {stock_us:.1f} us, with layer {ours_us:.1f} us "
              f"(+{ours_us - stock_us:.1f} us); correction {correction_us:.0f} us", flush=True)
        self.assertLess(ours_us - stock_us, 3.0)
        self.assertLess(correction_us, 1000.0)

    def test_case14_status_route(self) -> None:
        from fastapi import FastAPI
        from fastapi.testclient import TestClient

        self.k.ik(self.pose(roll=10), body_yaw=0.0)
        self.k.ik(self.pose(z=30), body_yaw=0.0)
        self.k.ik(self.pose(pitch=60), body_yaw=0.0)
        app = FastAPI()
        app.include_router(self.router)
        body = TestClient(app).get(self.layer.ROUTE_PREFIX + "/status").json()
        self.assertEqual(body["calls"], 3)
        self.assertEqual(body["corrected"], 2)
        self.assertEqual(body["corrected_by_step"], {"offsets": 1, "tilt": 1, "turn": 0})
        self.assertEqual(body["last_correction"]["requested"]["tilt_deg"], 60.0)
        self.assertLess(body["last_correction"]["played"]["tilt_deg"], 50.0)
        self.assertEqual(body["stops_deg"][0], [-48.0, 80.0])
        self.assertTrue(body["stops_checked_against_simulator_model"])

    def test_case14b_time_limit_setting(self) -> None:
        from fastapi import FastAPI
        from fastapi.testclient import TestClient

        app = FastAPI()
        app.include_router(self.router)
        client = TestClient(app)
        base = self.layer.ROUTE_PREFIX
        self.assertEqual(client.get(base + "/status").json()["time_limit_ms"], 1.0)
        answer = client.post(base + "/settings", json={"time_limit_ms": 5})
        self.assertEqual(answer.status_code, 200, answer.text)
        self.assertEqual(answer.json()["time_limit_ms"], 5.0)
        self.assertEqual(self.layer.TIME_LIMIT_S, 0.005)
        for bad in ({}, {"time_limit_ms": 0}, {"time_limit_ms": 25}, {"time_limit_ms": True},
                    {"time_limit_ms": "5"}, {"time_limit_ms": 5, "other": 1}):
            self.assertEqual(client.post(base + "/settings", json=bad).status_code, 422, bad)
        self.assertEqual(self.layer.TIME_LIMIT_S, 0.005)
        self.layer.revert()  # back to the default
        self.assertEqual(self.layer.TIME_LIMIT_S, 0.001)

    def test_case15_placo_untouched(self) -> None:
        try:
            from reachy_mini.kinematics import placo_kinematics
        except Exception:  # noqa: BLE001
            self.skipTest("placo not installed")
        self.assertIsNone(getattr(placo_kinematics.PlacoKinematics.ik, self.layer._MARKER, None))

    def test_case16_ranges_and_shape(self) -> None:
        config, model = self.paths
        ranges = self.layer.load_ranges(config, model)
        self.assertEqual(
            [[round(math.degrees(a)), round(math.degrees(b))] for a, b in zip(ranges["low"], ranges["high"])],
            [[-48, 80], [-80, 70], [-48, 80], [-80, 48], [-70, 80], [-80, 48]],
        )
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as fh:
            fh.write(Path(config).read_text().replace("lower_limit: 1502", "lower_limit: 1402", 1))
        with self.assertRaises(RuntimeError):
            self.layer.load_ranges(fh.name, model)
        os.unlink(fh.name)

        class Changed:
            def ik(self, pose, body_yaw=0.0):  # noqa: ANN001
                return pose

        with self.assertRaises(RuntimeError):
            self.layer._check_shape(Changed, self.abstract)
        self.layer.revert()
        with self.assertRaises(RuntimeError):  # start-up refuses it too
            self.layer._apply_to(Changed, self.abstract, None, *self.paths)
        self.assertFalse(self.layer.is_applied())

    # faster corrections (owner 2026-12-10): cases 18-25 -----------------------

    def _solve(self, body_yaw: float = 0.0):
        return lambda p: self.stock_ik(self.k, p, body_yaw)

    def _old(self, pose: np.ndarray, body_yaw: float):
        """The previous search: cold, 1/1024."""
        self.layer._HINTS.clear()
        with mock.patch.object(self.layer, "PRECISION", 1.0 / 1024):
            return self.layer.closest_reachable(pose, self._solve(body_yaw), True, body_yaw)

    def _sequence(self, name: str) -> list[tuple[np.ndarray, float]]:
        path = [p for p in _library("emotions") if p.stem == name]
        if not path:
            self.skipTest("Pollen's emotions are not in the Hugging Face cache")
        return [(pose, by) for pose, by in _frames(path[0]) if not self.stock_reachable(pose, by)]

    def test_case18_19_25_library_sequences(self) -> None:
        old_calls = new_calls = corrections = 0
        old_s = new_s = 0.0
        for name in ("cheerful1", "confused1", "yes_sad1"):
            frames = self._sequence(name)
            self.assertGreater(len(frames), 20, name)
            reference = []
            for pose, by in frames:
                tried = [0]
                start = time.perf_counter()
                self.layer._HINTS.clear()
                with mock.patch.object(self.layer, "PRECISION", 1.0 / 1024):
                    found = self.layer.closest_reachable(pose, self._solve(by), True, by, tried=tried)
                old_s += time.perf_counter() - start
                old_calls += tried[0]
                reference.append(found)
            self.layer._HINTS.clear()
            for (pose, by), old in zip(frames, reference):
                tried = [0]
                start = time.perf_counter()
                found = self.layer.closest_reachable(pose, self._solve(by), True, by, tried=tried)
                new_s += time.perf_counter() - start
                new_calls += tried[0]
                corrections += 1
                step, kept, joints, played = found
                self.assertTrue(self.ok(joints), name)  # case 18: always reachable
                np.testing.assert_array_equal(joints, self.stock(played, by))
                self.assertEqual(step, old[0], name)  # case 19: same step
                self.assertLessEqual(abs(kept - old[1]), self.layer.PRECISION + 1.0 / 1024, name)
        print(f"\n  library frames: {corrections} corrections; calculations per correction "
              f"old {old_calls / corrections:.1f}, new {new_calls / corrections:.1f}; "
              f"time old {old_s / corrections * 1e6:.0f} us, new {new_s / corrections * 1e6:.0f} us", flush=True)
        self.assertLessEqual(new_calls / corrections, 6.0)  # case 19
        self.assertLess(new_s, old_s / 2)  # case 25

    def test_case20_previous_answer_far_away(self) -> None:
        request = self.pose(roll=60)
        old = self._old(request, 0.0)
        self.layer._HINTS[old[0]] = (0.99, time.monotonic())
        found = self.layer.closest_reachable(request, self._solve(), True, 0.0)
        self.assertEqual(found[0], old[0])
        self.assertLessEqual(abs(found[1] - old[1]), self.layer.PRECISION + 1.0 / 1024)
        self.layer._HINTS[old[0]] = (0.01, time.monotonic())
        found = self.layer.closest_reachable(request, self._solve(), True, 0.0)
        self.assertLessEqual(abs(found[1] - old[1]), self.layer.PRECISION + 1.0 / 1024)
        self.assertTrue(self.ok(found[2]))

    def test_case21_old_or_other_step_hint_not_used(self) -> None:
        request = self.pose(roll=60)
        self.layer._HINTS.clear()
        cold = [0]
        expected = self.layer.closest_reachable(request, self._solve(), True, 0.0, tried=cold)
        seen: list[np.ndarray] = []

        def spy(p: np.ndarray) -> np.ndarray:
            seen.append(np.array(p))
            return self.stock_ik(self.k, p, 0.0)

        for hints in ({expected[0]: (0.123, time.monotonic() - 0.3)},  # too old
                      {"offsets": (0.123, time.monotonic())}):  # another step
            self.layer._HINTS.clear()
            self.layer._HINTS.update(hints)
            seen.clear()
            tried = [0]
            found = self.layer.closest_reachable(request, spy, True, 0.0, tried=tried)
            self.assertEqual(tried[0], cold[0], hints)
            self.assertEqual(found[1], expected[1], hints)

    def test_case22_time_limit(self) -> None:
        request = self.pose(roll=60, z=20)

        def slow(p: np.ndarray) -> np.ndarray:
            time.sleep(0.0004)
            return self.stock_ik(self.k, p, 0.0)

        self.layer._HINTS.clear()
        before = self.layer._STATS["cut_short"]
        start = time.perf_counter()
        found = self.layer.closest_reachable(request, slow, True, 0.0, deadline=start + self.layer.TIME_LIMIT_S)
        spent = time.perf_counter() - start
        self.assertTrue(self.ok(found[2]))
        self.assertLess(spent, self.layer.TIME_LIMIT_S + 0.0025)  # the limit, plus the calculation under way
        self.assertEqual(self.layer._STATS["cut_short"], before + 1)

    def test_case23_time_up_before_anything_found(self) -> None:
        request = self.pose(roll=60)  # no offsets: the tilt step
        self.layer._HINTS.clear()
        found = self.layer.closest_reachable(request, self._solve(), True, 0.0, deadline=time.perf_counter() - 1.0)
        self.assertIsNotNone(found)
        self.assertTrue(self.ok(found[2]))
        np.testing.assert_array_equal(found[2], self.stock(found[3]))

    def test_case24_reachable_untouched(self) -> None:
        self.layer._HINTS.clear()
        request = self.pose(roll=10, z=5)
        joints = self.k.ik(request, body_yaw=0.0)
        np.testing.assert_array_equal(joints, self.stock(request))
        self.assertEqual(self.layer._HINTS, {})
        self.assertEqual(self.layer._STATS["solves"], 0)

    def test_case17_revert(self) -> None:
        self.layer.revert()
        self.assertIs(self.AK.__dict__["ik"], self.stock_ik)
        self.assertFalse(self.layer.is_applied())
        self.assertEqual(self.router.routes, [])


def main() -> int:
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        return 0 if unittest.main(exit=False).result.wasSuccessful() else 1
    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== head-envelope on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)))
        status |= subprocess.run([sys.executable, __file__], env=env).returncode
    return status


if __name__ == "__main__":
    sys.exit(main())
