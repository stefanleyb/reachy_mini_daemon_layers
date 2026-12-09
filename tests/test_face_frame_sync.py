"""face-frame-sync hook, exercised against the REAL daemon classes it patches.

These tests import the installed ``reachy_mini`` (not a fake) so that every
attribute name, signature and stock-source fragment the hook relies on is
checked against the daemon version under test. The backend tests run the
stock 1.15.1 tracking methods on a hardware-free backend instance.

Run directly: ``python tests/test_face_frame_sync.py`` runs the suite once per
daemon version in ``DAEMON_REFS`` (real source exported from
``upstream/reachy_mini``, reported as the installed version). A version the
layer does not list would skip, so every listed version must be in the loop. GStreamer itself is
never started (it hangs on macOS); the probe and the AppSink wrapper are
tested with stand-ins, and were checked separately on the robot.
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
import os
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest import mock

import numpy as np


ROOT = Path(__file__).resolve().parent.parent

UPSTREAM_REPO = ROOT.parents[1] / "upstream" / "reachy_mini"
# Each daemon version is exported from upstream/reachy_mini and tested in its
# own process, reporting that version as the installed one (see main()).
DAEMON_REFS = {"1.15.1": "v1.15.1", "1.16.0": "v1.16.0"}


def _export(ref: str) -> Path:
    import subprocess

    target = ROOT / "tests" / ".daemon_src" / ref
    if not (target / "src" / "reachy_mini").is_dir():
        target.mkdir(parents=True, exist_ok=True)
        archive = subprocess.run(
            ["git", "-C", str(UPSTREAM_REPO), "archive", ref, "src/reachy_mini"],
            check=True, capture_output=True,
        ).stdout
        subprocess.run(["tar", "-x", "-C", str(target)], input=archive, check=True)
    return target / "src"


def _report_exported_daemon() -> None:
    """Make the exported tree look installed: its version, its location."""
    src = Path(os.environ["REACHY_MINI_UPSTREAM_SRC"])
    sys.path.insert(0, str(src))
    real_version, real_distribution = importlib.metadata.version, importlib.metadata.distribution

    class _Exported:
        def __init__(self, dist):
            self._dist = dist

        def __getattr__(self, name):
            return getattr(self._dist, name)

        def locate_file(self, path):
            return src / path

    def version(name):
        return os.environ["REACHY_MINI_DAEMON_VERSION"] if name == "reachy-mini" else real_version(name)

    def distribution(name):
        dist = real_distribution(name)
        return _Exported(dist) if name == "reachy-mini" else dist

    importlib.metadata.version, importlib.metadata.distribution = version, distribution


def _version_loop() -> int:
    import subprocess

    status = 0
    for name, ref in DAEMON_REFS.items():
        print(f"== {Path(__file__).name} on daemon {name} ({ref})", flush=True)
        env = dict(os.environ, REACHY_MINI_UPSTREAM_SRC=str(_export(ref)),
                   REACHY_MINI_DAEMON_VERSION=name)
        status |= subprocess.run([sys.executable, __file__], env=env).returncode
    return status


if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
    _report_exported_daemon()
MODULE_PATH = ROOT / "layers" / "face_frame_sync" / "face_frame_sync.py"
LOSS_PATH = ROOT / "layers" / "face_loss_return" / "face_loss_return.py"


def load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sync = load(MODULE_PATH, "face_frame_sync")
INSTALLED = importlib.metadata.version("reachy-mini")
SUPPORTED = INSTALLED in sync.COMPATIBLE_DAEMON_VERSIONS
SKIP_REASON = f"installed reachy-mini {INSTALLED} is not a version this layer targets"

if SUPPORTED:
    import gi

    gi.require_version("GstApp", "1.0")
    from gi.repository import GstApp  # noqa: E402
    from reachy_mini.daemon.backend import abstract  # noqa: E402
    from reachy_mini.daemon.backend.robot.backend import RobotBackend  # noqa: E402
    from reachy_mini.media import media_server  # noqa: E402
    from reachy_mini.utils.interpolation import linear_pose_interpolation  # noqa: E402
    from reachy_mini.vision import face_tracking  # noqa: E402
    from reachy_mini.vision.face_tracking import FaceObservation, FaceTracker  # noqa: E402


def yaw_pose(deg: float) -> np.ndarray:
    rad = np.radians(deg)
    pose = np.eye(4)
    pose[:3, :3] = [[np.cos(rad), -np.sin(rad), 0], [np.sin(rad), np.cos(rad), 0], [0, 0, 1]]
    return pose


K = np.array([[300.0, 0.0, 160.0], [0.0, 300.0, 120.0], [0.0, 0.0, 1.0]])
D = np.zeros(5)


class TimestampRegistryTest(unittest.TestCase):
    def test_pop_consumes_once(self) -> None:
        registry = sync.CameraFrameTimestamps()
        registry.record(7, 10.0)
        self.assertEqual(registry.pop(7), 10.0)
        self.assertIsNone(registry.pop(7))

    def test_pts_age_is_subtracted_only_when_plausible(self) -> None:
        registry = sync.CameraFrameTimestamps(max_source_age_s=2.0)
        self.assertAlmostEqual(
            registry.record(1, 10.0, frame_running_time_s=4.9, pipeline_running_time_s=5.0), 9.9)
        self.assertEqual(
            registry.record(2, 10.0, frame_running_time_s=1.0, pipeline_running_time_s=5.0), 10.0)
        self.assertEqual(
            registry.record(3, 10.0, frame_running_time_s=6.0, pipeline_running_time_s=5.0), 10.0)

    def test_capacity_drops_oldest(self) -> None:
        registry = sync.CameraFrameTimestamps(capacity=2)
        for offset in range(3):
            registry.record(offset, float(offset))
        self.assertIsNone(registry.pop(0))
        self.assertEqual(registry.pop(2), 2.0)


@unittest.skipUnless(SUPPORTED, SKIP_REASON)
class PoseHistoryTest(unittest.TestCase):
    def setUp(self) -> None:
        self.backend = types.SimpleNamespace()

    def test_interpolates_between_samples(self) -> None:
        sync.record_pose(self.backend, 1.0, yaw_pose(0))
        sync.record_pose(self.backend, 1.02, yaw_pose(10))
        got = sync.pose_at(self.backend, 1.01)
        want = linear_pose_interpolation(yaw_pose(0), yaw_pose(10), 0.5)
        np.testing.assert_allclose(got, want, atol=1e-9)

    def test_boundaries_accept_only_the_tolerance(self) -> None:
        sync.record_pose(self.backend, 1.0, yaw_pose(0))
        sync.record_pose(self.backend, 1.02, yaw_pose(10))
        np.testing.assert_allclose(sync.pose_at(self.backend, 0.96), yaw_pose(0))
        np.testing.assert_allclose(sync.pose_at(self.backend, 1.06), yaw_pose(10))
        self.assertIsNone(sync.pose_at(self.backend, 0.9))
        self.assertIsNone(sync.pose_at(self.backend, 1.2))

    def test_empty_history_has_no_pose(self) -> None:
        self.assertIsNone(sync.pose_at(self.backend, 1.0))

    def test_window_is_bounded(self) -> None:
        for i in range(400):
            sync.record_pose(self.backend, i * 0.02, yaw_pose(0))
        history = getattr(self.backend, sync._HISTORY_ATTR)
        self.assertLessEqual(history[-1][0] - history[1][0], sync.POSE_HISTORY_S)

    def test_recorded_pose_is_a_copy(self) -> None:
        pose = yaw_pose(0)
        sync.record_pose(self.backend, 1.0, pose)
        pose[0, 3] = 99.0
        self.assertEqual(sync.pose_at(self.backend, 1.0)[0, 3], 0.0)


@unittest.skipUnless(SUPPORTED, SKIP_REASON)
class InstallTest(unittest.TestCase):
    def tearDown(self) -> None:
        sync.revert()

    def originals(self) -> dict[str, object]:
        return {
            "ipc": media_server.GstMediaServer._build_ipc_branch,
            "pull": GstApp.AppSink.try_pull_sample,
            "run": FaceTracker._run,
            "process": FaceTracker._process_detections,
            "latest": FaceTracker.latest,
            "look_at": abstract.look_at_image_pose,
            "enable": RobotBackend.enable_head_tracking,
            "step": RobotBackend.step_head_tracking,
            "set": RobotBackend.set_tracking_face,
            "clear": RobotBackend.clear_tracking_aim,
        }

    def test_apply_marks_every_wrapper_and_revert_restores_all(self) -> None:
        before = self.originals()
        sync.apply()
        sync.apply()  # idempotent
        after = self.originals()
        for key, value in after.items():
            self.assertIsNot(value, before[key], key)
            self.assertEqual(getattr(value, "__face_frame_sync__", None), sync.VERSION, key)
        self.assertEqual(len(sync.patched_attributes()), 10)
        sync.revert()
        self.assertEqual(self.originals(), before)
        self.assertNotIn("enable_head_tracking", RobotBackend.__dict__)

    def test_refuses_an_unchecked_daemon_version_and_patches_nothing(self) -> None:
        before = self.originals()
        with mock.patch.object(sync.importlib.metadata, "version", return_value="9.9.9"):
            with self.assertRaisesRegex(RuntimeError, "not checked against reachy-mini 9.9.9"):
                sync.apply()
        self.assertFalse(sync.is_applied())
        self.assertEqual(self.originals(), before)

    def test_refuses_a_shadowing_package_copy(self) -> None:
        import reachy_mini

        with mock.patch.object(reachy_mini, "__file__", "/home/pollen/overlay/reachy_mini/__init__.py"):
            with self.assertRaisesRegex(RuntimeError, "not the installed"):
                sync.apply()
        self.assertFalse(sync.is_applied())

    def test_refuses_when_stock_source_changed_shape(self) -> None:
        real = sync.inspect.getsource

        def changed(function):
            text = real(function)
            return text.replace("T_world_head=self.get_current_head_pose()", "T_world_head=x")

        with mock.patch.object(sync.inspect, "getsource", side_effect=changed):
            with self.assertRaisesRegex(RuntimeError, "set_tracking_face changed shape"):
                sync.apply()
        self.assertFalse(sync.is_applied())

    def test_a_failed_patch_rolls_back_the_ones_already_installed(self) -> None:
        before = self.originals()
        with mock.patch.object(sync, "_wrap_latest", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                sync.apply()
        self.assertFalse(sync.is_applied())
        self.assertEqual(self.originals(), before)


class FakeMediaServer:
    """Stands in for GstMediaServer after the probe wrapper has run."""

    def __init__(self, attached: bool = True) -> None:
        self.camera_specs = object()
        setattr(self, sync._PROBE_ATTR, attached)
        sync._registry(self)

    @property
    def registry(self):
        return getattr(self, sync._REGISTRY_ATTR)


@unittest.skipUnless(SUPPORTED, SKIP_REASON)
class DetectorTest(unittest.TestCase):
    def setUp(self) -> None:
        sync.apply()
        self.tracker = FaceTracker()
        self.media = FakeMediaServer()
        setattr(self.tracker, sync._LOOKUP_ATTR, self.media.registry.pop)
        setattr(self.tracker, sync._MEDIA_ATTR, self.media)

    def tearDown(self) -> None:
        sync._tls.offset = None
        sync.revert()

    def process(self, offset, post_detection_time: float):
        sync._tls.offset = offset
        self.tracker._process_detections([], 320, 240, K, D, post_detection_time)
        return self.drain()

    def drain(self):
        obs = None
        while not self.tracker._observations.empty():
            obs = self.tracker._observations.get_nowait()
        return obs

    def test_observation_carries_the_capture_time(self) -> None:
        self.media.registry.record(5, 10.0)
        obs = self.process(5, 10.3)
        # Moved back by the measured camera lag (see CAPTURE_TIME_LAG_S).
        self.assertAlmostEqual(obs.timestamp, 10.0 - sync.CAPTURE_TIME_LAG_S)
        self.assertAlmostEqual(sync.CAPTURE_TIME_LAG_S, 0.012)

    def test_frame_without_capture_time_is_dropped(self) -> None:
        self.assertIsNone(self.process(6, 10.3))
        self.assertIsNone(self.process(None, 10.3))

    def test_capture_time_after_processing_is_rejected(self) -> None:
        self.media.registry.record(5, 11.0)
        self.assertIsNone(self.process(5, 10.3))

    def test_offset_is_consumed_by_one_frame(self) -> None:
        self.media.registry.record(5, 10.0)
        self.process(5, 10.3)
        self.assertIsNone(sync._tls.offset)

    def test_stock_timing_when_probe_detached(self) -> None:
        setattr(self.media, sync._PROBE_ATTR, False)
        obs = self.process(5, 10.3)
        self.assertEqual(obs.timestamp, 10.3)

    def test_stock_timing_for_a_tracker_without_lookup(self) -> None:
        plain = FaceTracker()
        plain._process_detections([], 320, 240, K, D, 4.2)
        self.assertEqual(plain._observations.get_nowait().timestamp, 4.2)

    def test_unmatched_frames_warn_once(self) -> None:
        with self.assertLogs("face_frame_sync", "WARNING") as logs:
            for _ in range(sync.UNMATCHED_WARNING_AFTER + 5):
                self.process(1, 10.0)
        self.assertEqual(len(logs.records), 1)


class AppSinkWrapperTest(unittest.TestCase):
    def sample(self, offset: int):
        buffer = types.SimpleNamespace(offset=offset)
        return types.SimpleNamespace(get_buffer=lambda: buffer)

    def test_records_offset_only_on_a_tracker_thread(self) -> None:
        pulled = iter([self.sample(3), self.sample(4), None])
        wrapper = sync._wrap_try_pull_sample(lambda self, timeout: next(pulled))
        sync._tls.tracker = None
        sync._tls.offset = None
        wrapper(object(), 1)
        self.assertIsNone(sync._tls.offset)
        sync._tls.tracker = object()
        try:
            wrapper(object(), 1)
            self.assertEqual(sync._tls.offset, 4)
            wrapper(object(), 1)
            self.assertIsNone(sync._tls.offset)
        finally:
            sync._tls.tracker = None
            sync._tls.offset = None

    def test_run_wrapper_scopes_the_thread_state(self) -> None:
        seen = []
        run = sync._wrap_run(lambda self: seen.append(sync._tls.tracker))
        marker = object()
        run(marker)
        self.assertEqual(seen, [marker])
        self.assertIsNone(sync._tls.tracker)


def bare_backend(media=None, current_pose=None) -> "RobotBackend":
    """A RobotBackend with only the tracking state the stock methods touch."""
    backend = object.__new__(RobotBackend)
    import logging

    backend.logger = logging.getLogger("test-backend")
    backend.ik_required = False
    backend._tracking_enabled = False
    backend._tracking_requested_weight = 1.0
    backend._tracking_weight = 0.0
    backend._tracking_alpha = 0.15
    backend._tracking_lost_timeout = 2.0
    backend._tracking_aim = None
    backend._tracking_target_pose = None
    backend._last_face_seen = None
    backend._tracker = None
    backend._tracking_lock = threading.Lock()
    backend._face_target = abstract.FaceTarget()
    backend.T_head_cam = abstract.default_head_to_camera_transform()
    backend._media_server = media
    backend.current = yaw_pose(0) if current_pose is None else current_pose
    backend.get_current_head_pose = lambda: backend.current.copy()
    return backend


@unittest.skipUnless(SUPPORTED, SKIP_REASON)
class BackendTest(unittest.TestCase):
    def setUp(self) -> None:
        sync.apply()
        self.start = mock.patch.object(FaceTracker, "start").start()
        mock.patch.object(FaceTracker, "set_active").start()
        self.media = FakeMediaServer()
        self.backend = bare_backend(self.media)
        self.assertTrue(self.backend.enable_head_tracking(1.0))

    def tearDown(self) -> None:
        mock.patch.stopall()
        sync.revert()

    def observe(self, capture_time: float, center=(0.4, 0.0)) -> None:
        self.backend._tracker._observations.put(
            FaceObservation(center, 0.0, 320, 240, K, D, capture_time))

    def test_enable_creates_a_synced_tracker_before_it_starts(self) -> None:
        tracker = self.backend._tracker
        self.assertTrue(sync.tracker_synced(tracker))
        self.start.assert_called_once()

    def test_no_frame_sync_without_an_attached_probe(self) -> None:
        backend = bare_backend(FakeMediaServer(attached=False))
        backend.enable_head_tracking(1.0)
        self.assertFalse(sync.tracker_synced(backend._tracker))

    def test_projects_with_the_pose_at_capture_time(self) -> None:
        # Head was at 0 deg when the frame was captured; it has since turned 20 deg.
        with mock.patch.object(sync.time, "monotonic", return_value=100.0):
            self.backend.step_head_tracking()
        self.backend.current = yaw_pose(20)
        self.observe(100.0)
        with mock.patch.object(sync.time, "monotonic", return_value=100.02):
            self.backend.step_head_tracking()
        synced_target = self.backend._tracking_target_pose

        # Stock 1.15.1 with the head still at 0 deg aims exactly there.
        sync.revert()
        stock = bare_backend(None, current_pose=yaw_pose(0))
        stock._tracking_enabled = True
        stock.set_tracking_face((0.4, 0.0), 0.0, 320, 240, K, D, 100.0)
        np.testing.assert_allclose(synced_target, stock._tracking_target_pose, atol=1e-9)

        # ...and differs from what stock does with the head at 20 deg (the bug).
        moved = bare_backend(None, current_pose=yaw_pose(20))
        moved._tracking_enabled = True
        moved.set_tracking_face((0.4, 0.0), 0.0, 320, 240, K, D, 100.0)
        self.assertGreater(np.abs(synced_target - moved._tracking_target_pose).max(), 0.05)

    def test_observation_without_a_frame_pose_is_neither_latched_nor_seen(self) -> None:
        with mock.patch.object(sync.time, "monotonic", return_value=100.0):
            self.backend.step_head_tracking()
        self.observe(50.0)  # long before any recorded pose
        with mock.patch.object(sync.time, "monotonic", return_value=100.02):
            self.backend.step_head_tracking()
        self.assertIsNone(self.backend._tracking_target_pose)
        self.assertIsNone(self.backend._last_face_seen)

    def test_lost_face_report_still_reaches_the_backend(self) -> None:
        with mock.patch.object(sync.time, "monotonic", return_value=100.0):
            self.backend.step_head_tracking()
        self.observe(50.0, center=None)
        self.backend.step_head_tracking()
        self.assertFalse(self.backend._face_target.detected)
        self.assertEqual(self.backend._face_target.ts, 50.0)

    def test_look_at_is_untouched_outside_a_synced_call(self) -> None:
        self.assertIsNone(getattr(sync._tls, "frame_pose", None))
        with mock.patch.object(sync.time, "monotonic", return_value=100.0):
            self.backend.step_head_tracking()
        self.observe(100.0)
        self.backend.step_head_tracking()
        self.assertIsNone(getattr(sync._tls, "frame_pose", None))

    def test_clear_tracking_aim_clears_the_history(self) -> None:
        with mock.patch.object(sync.time, "monotonic", return_value=100.0):
            self.backend.step_head_tracking()
        self.backend.clear_tracking_aim()
        self.assertEqual(len(getattr(self.backend, sync._HISTORY_ATTR)), 0)

    def test_disable_then_enable_gives_a_new_synced_tracker(self) -> None:
        mock.patch.object(FaceTracker, "stop").start()
        first = self.backend._tracker
        self.backend.disable_head_tracking()
        self.backend.enable_head_tracking(1.0)
        self.assertIsNot(self.backend._tracker, first)
        self.assertTrue(sync.tracker_synced(self.backend._tracker))


@unittest.skipUnless(SUPPORTED, SKIP_REASON)
class CompositionTest(unittest.TestCase):
    """Applied after face-loss-return, as the catalog order (30 then 90) does."""

    def setUp(self) -> None:
        self.loss = load(LOSS_PATH, "face_loss_return_for_composition")
        self.loss.apply()
        sync.apply()

    def tearDown(self) -> None:
        sync.revert()
        self.loss.revert()

    def test_face_loss_return_still_verifies_with_frame_sync_on_top(self) -> None:
        # The face-loss verifier reads its marker from the OUTERMOST
        # step_head_tracking. Found on the robot 2026-12-02: the frame-sync
        # wrapper hid it and the manager rolled the enable back.
        step = RobotBackend.step_head_tracking
        self.assertEqual(getattr(step, "__face_loss_return__", None), self.loss.VERSION)
        self.assertEqual(getattr(step, "__face_frame_sync__", None), sync.VERSION)

    def test_both_wrappers_stay_in_the_step_chain(self) -> None:
        step = RobotBackend.step_head_tracking
        self.assertEqual(step.__face_frame_sync__, sync.VERSION)
        sync.revert()
        self.assertEqual(
            getattr(RobotBackend.step_head_tracking, "__face_loss_return__", None),
            self.loss.VERSION,
        )


if __name__ == "__main__":
    if os.environ.get("REACHY_MINI_UPSTREAM_SRC"):
        unittest.main()
    sys.exit(_version_loop())
