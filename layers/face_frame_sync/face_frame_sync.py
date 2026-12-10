"""Project each detected face with the head pose at the frame's capture time.

The problem (still present in daemon 1.15.1)
--------------------------------------------
``Backend.set_tracking_face`` projects a detected face into a world-frame aim
with ``get_current_head_pose()``: the head pose *now*. The camera frame was
captured earlier, and while the head is moving the two disagree, so the aim is
computed from the wrong viewpoint and the head overshoots. The observation
timestamp the stock daemon passes along is ``time.monotonic()`` taken *after*
detection; it is only reported in ``FaceTarget.ts``.

This layer is the hook form of the hardware-accepted overlay ``08d9e40ca``
(upstream PR #1396). It wraps existing methods instead of shipping a copy of
the daemon package, so the rest of the installed daemon stays in force.

How it fits together
--------------------
1. Camera side -- ``GstMediaServer._build_ipc_branch``: after the stock branch
   is built, a buffer probe on the ``unixfdsink`` sink pad records the capture
   time of each frame handed to local IPC, keyed by the buffer offset (which
   ``unixfdsrc`` preserves while it resets PTS). Same pad as the overlay used.
2. Detector side -- ``FaceTracker``: a wrapper on ``GstApp.AppSink
   .try_pull_sample``, active only on the face-tracker thread, remembers the
   offset of the frame just pulled. ``_process_detections`` then receives that
   frame's capture time instead of the post-detection clock, or the frame is
   dropped when its capture time is unknown (the overlay's behavior).
3. Backend side -- ``RobotBackend``: ``step_head_tracking`` keeps a 3 s history
   of measured head poses; an observation is only used when the pose at its
   capture time can be interpolated, and ``set_tracking_face`` then projects it
   with that pose (substituted into its ``look_at_image_pose`` call).

Fail-safe boundary
------------------
Frame-time mode is only switched on for a tracker when the camera probe was
actually attached; otherwise the stock behavior runs unchanged. ``apply``
refuses (raises) on any daemon whose version or source structure it was not
checked against, rather than half-patching it.
"""

from __future__ import annotations

from collections import OrderedDict, deque
import functools
import importlib.metadata
import inspect
import logging
from pathlib import Path
import threading
import time
from typing import Any, Callable


VERSION = "2026-12-09.1"
COMPATIBLE_DAEMON_VERSIONS = ("1.15.1", "1.16.0")
POSE_HISTORY_S = 3.0
# A frame can precede the first control tick by a fraction of one 50 Hz period
# when tracking is enabled. Accept that boundary only.
BOUNDARY_TOLERANCE_S = 0.05
MAX_SOURCE_AGE_S = 2.0
# Camera lag: the camera's timestamp comes about 12 ms AFTER the moment the
# picture actually shows, so each capture time is moved back by this amount.
# Where it comes from: on 2026-12-07 a still person sat in front of the robot
# while its head swung by itself at up to ~150 deg/s (the "sweep" trial of
# tools/capture_time_tracking_test). Without this correction, every frame
# placed the person ahead in the turning direction by 1.2-1.4 deg per 100 deg/s
# of head speed, which is a 12-14 ms timing error; five runs, in normal and dim
# light alike (so it does not seem to depend on exposure). With it, the drift
# measured 0.05 deg per 100 deg/s. Measured on one Wireless robot, camera at
# 1280x720; results in tools/capture_time_tracking_test/RESULTS_2026-12-07.md.
CAPTURE_TIME_LAG_S = 0.012
TIMESTAMP_CAPACITY = 128
# Warn once if this many consecutive frames cannot be matched to a capture time.
UNMATCHED_WARNING_AFTER = 100

_MARKER = "__face_frame_sync__"
_REGISTRY_ATTR = "_face_frame_sync_timestamps"
_PROBE_ATTR = "_face_frame_sync_probe_attached"
_LOOKUP_ATTR = "_face_frame_sync_lookup"
_MEDIA_ATTR = "_face_frame_sync_media_server"
_POSE_CHECK_ATTR = "_face_frame_sync_pose_available"
_HISTORY_ATTR = "_face_frame_sync_pose_history"
_UNMATCHED_ATTR = "_face_frame_sync_unmatched"

logger = logging.getLogger("face_frame_sync")

# Per-thread state: the tracker running on this thread, the offset of the frame
# it last pulled, and the frame-time head pose for one set_tracking_face call.
_tls = threading.local()

# (owner, attribute name) -> original value, for revert().
_ORIGINAL: dict[tuple[Any, str], Any] = {}

# Stock source fragments this layer's wrappers depend on. If upstream changes
# any of them the hook must be reviewed again, so apply() refuses.
_REQUIRED_SOURCE = {
    "set_tracking_face": "T_world_head=self.get_current_head_pose()",
    "step_head_tracking": "obs = self._tracker.latest()",
    "enable_head_tracking": "self._tracker = FaceTracker()",
    "_run": "sample = appsink.try_pull_sample(",
    "_process_detections_call": "time.monotonic(),",
    "_build_ipc_branch": 'Gst.ElementFactory.make("unixfdsink")',
}


class CameraFrameTimestamps:
    """Bounded, thread-safe timestamp handoff keyed by camera frame offset.

    The media pipeline records the capture time before IPC; the face tracker
    consumes it after receiving the same frame offset.
    """

    def __init__(
        self,
        capacity: int = TIMESTAMP_CAPACITY,
        max_source_age_s: float = MAX_SOURCE_AGE_S,
    ) -> None:
        self._capacity = max(int(capacity), 1)
        self._max_source_age_s = max(float(max_source_age_s), 0.0)
        self._timestamps: OrderedDict[int, float] = OrderedDict()
        self._lock = threading.Lock()

    def record(
        self,
        frame_offset: int,
        handoff_monotonic: float,
        *,
        frame_running_time_s: float | None = None,
        pipeline_running_time_s: float | None = None,
    ) -> float:
        """Record one frame and return the selected monotonic timestamp.

        When the producer PTS is usable, its age relative to the producer
        pipeline clock is subtracted from the handoff time. Otherwise the
        handoff time itself is the closest reliable pre-IPC timestamp.
        """
        timestamp = float(handoff_monotonic)
        if frame_running_time_s is not None and pipeline_running_time_s is not None:
            age_s = float(pipeline_running_time_s) - float(frame_running_time_s)
            if 0.0 <= age_s <= self._max_source_age_s:
                timestamp -= age_s
        with self._lock:
            self._timestamps[int(frame_offset)] = timestamp
            self._timestamps.move_to_end(int(frame_offset))
            while len(self._timestamps) > self._capacity:
                self._timestamps.popitem(last=False)
        return timestamp

    def pop(self, frame_offset: int) -> float | None:
        """Consume the timestamp associated with ``frame_offset`` if present."""
        with self._lock:
            return self._timestamps.pop(int(frame_offset), None)

    def clear(self) -> None:
        """Discard timestamps from a stopped or rebuilt media pipeline."""
        with self._lock:
            self._timestamps.clear()


# ---------------------------------------------------------------- camera side


def _registry(media_server: Any) -> CameraFrameTimestamps:
    registry = getattr(media_server, _REGISTRY_ATTR, None)
    if registry is None:
        registry = CameraFrameTimestamps()
        setattr(media_server, _REGISTRY_ATTR, registry)
    return registry


def _iterate_elements(pipeline: Any) -> list[Any]:
    from gi.repository import Gst  # type: ignore[import-untyped]

    found: list[Any] = []
    iterator = pipeline.iterate_elements()
    while True:
        result, element = iterator.next()
        if result == Gst.IteratorResult.OK:
            found.append(element)
        elif result == Gst.IteratorResult.RESYNC:
            iterator.resync()
            found.clear()
        else:
            return found


def _find_unixfdsink(pipeline: Any) -> Any:
    for element in _iterate_elements(pipeline):
        factory = element.get_factory()
        if factory is not None and factory.get_name() == "unixfdsink":
            return element
    return None


def _make_probe(registry: CameraFrameTimestamps, pipeline: Any) -> Callable[..., Any]:
    from gi.repository import Gst  # type: ignore[import-untyped]

    def record_capture_time(pad: Any, info: Any) -> Any:
        """Remember producer time for the exact frame handed to local IPC."""
        buffer = info.get_buffer()
        if buffer is None:
            return Gst.PadProbeReturn.OK
        offset = int(buffer.offset)
        if offset == int(Gst.BUFFER_OFFSET_NONE):
            return Gst.PadProbeReturn.OK
        handoff_monotonic = time.monotonic()
        frame_running_s: float | None = None
        running_s: float | None = None
        try:
            pts = int(buffer.pts)
            running = int(pipeline.get_current_running_time())
            segment_event = pad.get_sticky_event(Gst.EventType.SEGMENT, 0)
            if segment_event is not None and pts != int(Gst.CLOCK_TIME_NONE):
                segment = segment_event.parse_segment()
                frame_running = int(segment.to_running_time(Gst.Format.TIME, pts))
                if frame_running != int(Gst.CLOCK_TIME_NONE):
                    frame_running_s = frame_running / float(Gst.SECOND)
            if running != int(Gst.CLOCK_TIME_NONE):
                running_s = running / float(Gst.SECOND)
        except Exception:  # noqa: BLE001
            # Timing metadata must never interrupt the camera path. The
            # pre-IPC handoff instant remains a safe, slightly later fallback.
            pass
        registry.record(
            offset,
            handoff_monotonic,
            frame_running_time_s=frame_running_s,
            pipeline_running_time_s=running_s,
        )
        return Gst.PadProbeReturn.OK

    return record_capture_time


def _wrap_build_ipc_branch(original: Callable[..., Any]) -> Callable[..., Any]:
    def build_ipc_branch(self: Any, tee: Any, pipeline: Any, *args: Any, **kwargs: Any) -> Any:
        registry = _registry(self)
        registry.clear()
        setattr(self, _PROBE_ATTR, False)
        result = original(self, tee, pipeline, *args, **kwargs)
        try:
            from gi.repository import Gst  # type: ignore[import-untyped]

            sink = _find_unixfdsink(pipeline)
            pad = sink.get_static_pad("sink") if sink is not None else None
            if pad is None:
                logger.warning("face-frame-sync: no unixfdsink pad; stock timing kept")
                return result
            pad.add_probe(Gst.PadProbeType.BUFFER, _make_probe(registry, pipeline))
            setattr(self, _PROBE_ATTR, True)
            logger.info("face-frame-sync %s: capture-time probe attached", VERSION)
        except Exception as exc:  # noqa: BLE001 - never break the camera path
            logger.error("face-frame-sync: probe not attached (%s); stock timing kept", exc)
        return result

    return build_ipc_branch


# -------------------------------------------------------------- detector side


def tracker_synced(tracker: Any) -> bool:
    """Frame-time mode is on: a lookup is set AND the probe is attached now.

    Checked on every use, so a pipeline rebuild whose probe failed to attach
    returns the tracker to stock timing instead of dropping every frame.
    """
    media_server = getattr(tracker, _MEDIA_ATTR, None)
    return (
        getattr(tracker, _LOOKUP_ATTR, None) is not None
        and media_server is not None
        and bool(getattr(media_server, _PROBE_ATTR, False))
    )


def _wrap_try_pull_sample(original: Callable[..., Any]) -> Callable[..., Any]:
    def try_pull_sample(self: Any, *args: Any, **kwargs: Any) -> Any:
        sample = original(self, *args, **kwargs)
        if getattr(_tls, "tracker", None) is not None:
            buffer = sample.get_buffer() if sample is not None else None
            _tls.offset = int(buffer.offset) if buffer is not None else None
        return sample

    return try_pull_sample


def _wrap_run(original: Callable[..., Any]) -> Callable[..., Any]:
    def run(self: Any, *args: Any, **kwargs: Any) -> Any:
        _tls.tracker = self
        _tls.offset = None
        try:
            return original(self, *args, **kwargs)
        finally:
            _tls.tracker = None
            _tls.offset = None

    return run


def _note_unmatched(tracker: Any, matched: bool) -> None:
    if matched:
        setattr(tracker, _UNMATCHED_ATTR, 0)
        return
    count = int(getattr(tracker, _UNMATCHED_ATTR, 0)) + 1
    setattr(tracker, _UNMATCHED_ATTR, count)
    if count == UNMATCHED_WARNING_AFTER:
        logger.warning(
            "face-frame-sync: %d consecutive frames had no capture time; "
            "face tracking is receiving no usable frames", count,
        )


def _wrap_process_detections(original: Callable[..., Any]) -> Callable[..., Any]:
    def process_detections(
        self: Any,
        faces: Any,
        width: int,
        height: int,
        camera_matrix: Any,
        distortion: Any,
        timestamp: float,
        *args: Any,
        **kwargs: Any,
    ) -> Any:
        if not tracker_synced(self):
            _tls.offset = None
            return original(self, faces, width, height, camera_matrix, distortion,
                            timestamp, *args, **kwargs)
        offset = getattr(_tls, "offset", None)
        _tls.offset = None
        capture = getattr(self, _LOOKUP_ATTR)(offset) if offset is not None else None
        if capture is None or capture > float(timestamp):
            # Same as the overlay: a frame whose mapping is lost is not used.
            _note_unmatched(self, False)
            return None
        _note_unmatched(self, True)
        # The picture shows the scene CAPTURE_TIME_LAG_S before its stamp.
        return original(self, faces, width, height, camera_matrix, distortion,
                        capture - CAPTURE_TIME_LAG_S, *args, **kwargs)

    return process_detections


def _wrap_latest(original: Callable[..., Any]) -> Callable[..., Any]:
    def latest(self: Any) -> Any:
        observation = original(self)
        check = getattr(self, _POSE_CHECK_ATTR, None)
        if (
            observation is not None
            and check is not None
            and tracker_synced(self)
            and observation.center is not None
            and not check(observation.timestamp)
        ):
            # No head pose at capture time: neither latch nor count as seen.
            return None
        return observation

    return latest


# --------------------------------------------------------------- backend side


def _history(backend: Any) -> deque:
    history = getattr(backend, _HISTORY_ATTR, None)
    if history is None:
        history = deque()
        setattr(backend, _HISTORY_ATTR, history)
    return history


def record_pose(backend: Any, timestamp: float, pose: Any) -> None:
    """Append one measured world-head pose and drop entries past the window."""
    history = _history(backend)
    history.append((float(timestamp), pose.copy()))
    oldest = float(timestamp) - POSE_HISTORY_S
    while len(history) > 1 and history[1][0] < oldest:
        history.popleft()


def pose_at(backend: Any, timestamp: float) -> Any:
    """Interpolate the measured head pose at a camera-frame timestamp."""
    from reachy_mini.utils.interpolation import (  # type: ignore[import-untyped]
        linear_pose_interpolation,
    )

    history = list(_history(backend))
    if not history:
        return None
    first_ts, first_pose = history[0]
    last_ts, last_pose = history[-1]
    if timestamp <= first_ts:
        return first_pose.copy() if first_ts - timestamp <= BOUNDARY_TOLERANCE_S else None
    if timestamp >= last_ts:
        return last_pose.copy() if timestamp - last_ts <= BOUNDARY_TOLERANCE_S else None
    previous_ts, previous_pose = history[0]
    for next_ts, next_pose in history[1:]:
        if timestamp <= next_ts:
            span = next_ts - previous_ts
            alpha = 0.0 if span <= 0 else (timestamp - previous_ts) / span
            return linear_pose_interpolation(previous_pose, next_pose, alpha)
        previous_ts, previous_pose = next_ts, next_pose
    return None


def _frame_sync_active(backend: Any) -> bool:
    tracker = getattr(backend, "_tracker", None)
    return tracker is not None and tracker_synced(tracker)


def _prepare_tracker(backend: Any, weight: float, tracker_class: type) -> None:
    """Create the tracker before the stock method does, with frame timing set.

    The stock ``enable_head_tracking`` only constructs a tracker when none
    exists, so creating it here first means the detector thread starts with
    the lookup already in place: no frame is processed with stock timing.
    """
    media_server = getattr(backend, "_media_server", None)
    if media_server is None or float(weight) <= 0.0:
        return
    if not getattr(media_server, _PROBE_ATTR, False):
        return  # no capture times are being recorded: keep stock behavior
    with backend._tracking_lock:
        if backend._tracker is None:
            backend._tracker = tracker_class()
        tracker = backend._tracker
        setattr(tracker, _LOOKUP_ATTR, _registry(media_server).pop)
        setattr(tracker, _MEDIA_ATTR, media_server)
        setattr(tracker, _POSE_CHECK_ATTR,
                lambda timestamp: pose_at(backend, timestamp) is not None)


def _wrap_enable_head_tracking(
    original: Callable[..., Any], tracker_class: type
) -> Callable[..., Any]:
    def enable_head_tracking(self: Any, weight: float = 1.0, *args: Any, **kwargs: Any) -> Any:
        try:
            _prepare_tracker(self, weight, tracker_class)
        except Exception as exc:  # noqa: BLE001 - fall back to stock tracking
            logger.error("face-frame-sync: tracker not prepared (%s)", exc)
        return original(self, weight, *args, **kwargs)

    return enable_head_tracking


def _wrap_step_head_tracking(original: Callable[..., Any]) -> Callable[..., Any]:
    def step_head_tracking(self: Any, *args: Any, **kwargs: Any) -> Any:
        if (
            getattr(self, "_tracking_enabled", False)
            and float(getattr(self, "_tracking_requested_weight", 0.0)) > 0.0
            and _frame_sync_active(self)
        ):
            record_pose(self, time.monotonic(), self.get_current_head_pose())
        return original(self, *args, **kwargs)

    return step_head_tracking


def _wrap_set_tracking_face(original: Callable[..., Any]) -> Callable[..., Any]:
    def set_tracking_face(
        self: Any,
        center: Any,
        roll: Any,
        width: int,
        height: int,
        camera_matrix: Any,
        distortion: Any,
        timestamp: float,
        *args: Any,
        **kwargs: Any,
    ) -> Any:
        if center is None or not _frame_sync_active(self):
            return original(self, center, roll, width, height, camera_matrix,
                            distortion, timestamp, *args, **kwargs)
        frame_pose = pose_at(self, timestamp)
        if frame_pose is None:
            return None  # latest() already filters these; never use "now" instead
        _tls.frame_pose = frame_pose
        try:
            return original(self, center, roll, width, height, camera_matrix,
                            distortion, timestamp, *args, **kwargs)
        finally:
            _tls.frame_pose = None

    return set_tracking_face


def _wrap_look_at_image_pose(original: Callable[..., Any]) -> Callable[..., Any]:
    def look_at_image_pose(*args: Any, **kwargs: Any) -> Any:
        frame_pose = getattr(_tls, "frame_pose", None)
        if frame_pose is not None and "T_world_head" in kwargs:
            kwargs["T_world_head"] = frame_pose
        return original(*args, **kwargs)

    return look_at_image_pose


def _wrap_clear_tracking_aim(original: Callable[..., Any]) -> Callable[..., Any]:
    def clear_tracking_aim(self: Any, *args: Any, **kwargs: Any) -> Any:
        result = original(self, *args, **kwargs)
        _history(self).clear()
        return result

    return clear_tracking_aim


# ------------------------------------------------------------- installation


def _check_compatible(abstract: Any, face_tracking: Any, media_server: Any) -> None:
    """Refuse a daemon this layer was not checked against."""
    import reachy_mini  # type: ignore[import-untyped]

    version = importlib.metadata.version("reachy-mini")
    if version not in COMPATIBLE_DAEMON_VERSIONS:
        raise RuntimeError(
            f"face-frame-sync {VERSION} is not checked against reachy-mini {version}"
        )
    installed = Path(
        importlib.metadata.distribution("reachy-mini").locate_file("reachy_mini/__init__.py")
    ).resolve()
    loaded = Path(reachy_mini.__file__).resolve()
    if installed != loaded:
        raise RuntimeError(
            f"reachy_mini is loaded from {loaded}, not the installed {installed}"
        )
    sources = {
        "set_tracking_face": abstract.Backend.set_tracking_face,
        "step_head_tracking": abstract.Backend.step_head_tracking,
        "enable_head_tracking": abstract.Backend.enable_head_tracking,
        "_run": face_tracking.FaceTracker._run,
        "_process_detections_call": face_tracking.FaceTracker._run,
        "_build_ipc_branch": media_server.GstMediaServer._build_ipc_branch,
    }
    for key, function in sources.items():
        if _REQUIRED_SOURCE[key] not in inspect.getsource(function):
            raise RuntimeError(f"stock {key} changed shape; face-frame-sync must be reviewed")


def _patch(owner: Any, name: str, replacement: Callable[..., Any]) -> None:
    _ORIGINAL[(owner, name)] = owner.__dict__.get(name, _MISSING)
    # Inherit the wrapped function's attributes, including other layers'
    # version markers: their verifiers read them from the outermost wrapper
    # (face-loss-return also wraps RobotBackend.step_head_tracking).
    functools.update_wrapper(replacement, getattr(owner, name))
    setattr(replacement, _MARKER, VERSION)
    setattr(owner, name, replacement)


_MISSING = object()


def apply() -> None:
    """Install every wrapper, or none of them."""
    if _ORIGINAL:
        return  # idempotent
    import gi  # type: ignore[import-untyped]

    gi.require_version("GstApp", "1.0")
    from gi.repository import GstApp  # type: ignore[import-untyped]
    from reachy_mini.daemon.backend import abstract  # type: ignore[import-untyped]
    from reachy_mini.daemon.backend.robot.backend import (  # type: ignore[import-untyped]
        RobotBackend,
    )
    from reachy_mini.media import media_server  # type: ignore[import-untyped]
    from reachy_mini.vision import face_tracking  # type: ignore[import-untyped]

    _check_compatible(abstract, face_tracking, media_server)

    server = media_server.GstMediaServer
    tracker = face_tracking.FaceTracker
    try:
        _patch(server, "_build_ipc_branch", _wrap_build_ipc_branch(server._build_ipc_branch))
        _patch(GstApp.AppSink, "try_pull_sample",
               _wrap_try_pull_sample(GstApp.AppSink.try_pull_sample))
        _patch(tracker, "_run", _wrap_run(tracker._run))
        _patch(tracker, "_process_detections",
               _wrap_process_detections(tracker._process_detections))
        _patch(tracker, "latest", _wrap_latest(tracker.latest))
        _patch(abstract, "look_at_image_pose",
               _wrap_look_at_image_pose(abstract.look_at_image_pose))
        # RobotBackend, like the other layers: face-loss-return wraps
        # RobotBackend.step_head_tracking, so patching Backend would be bypassed.
        _patch(RobotBackend, "enable_head_tracking",
               _wrap_enable_head_tracking(RobotBackend.enable_head_tracking, abstract.FaceTracker))
        _patch(RobotBackend, "step_head_tracking",
               _wrap_step_head_tracking(RobotBackend.step_head_tracking))
        _patch(RobotBackend, "set_tracking_face",
               _wrap_set_tracking_face(RobotBackend.set_tracking_face))
        _patch(RobotBackend, "clear_tracking_aim",
               _wrap_clear_tracking_aim(RobotBackend.clear_tracking_aim))
    except Exception:
        revert()
        raise


def revert() -> None:
    """Restore every patched attribute (primarily for isolated tests)."""
    for (owner, name), original in reversed(list(_ORIGINAL.items())):
        if original is _MISSING:
            delattr(owner, name)
        else:
            setattr(owner, name, original)
    _ORIGINAL.clear()


def is_applied() -> bool:
    return bool(_ORIGINAL)


def patched_attributes() -> list[tuple[Any, str]]:
    return list(_ORIGINAL)
