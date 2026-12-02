# Face Frame-Synchronization Layer

Projects each detected face with the head pose **at the moment the camera
captured the frame**, instead of the head pose when detection finished. While
the head moves, the stock daemon (still true in 1.15.1) mixes a frame from the
past with the head pose of now, so the aim is computed from the wrong viewpoint
and the head overshoots.

This is the hook form of the hardware-accepted overlay `08d9e40ca`, proposed
upstream as
[pollen-robotics/reachy_mini#1396 — *fix(tracking): prevent overshoot from stale
camera frames*](https://github.com/pollen-robotics/reachy_mini/pull/1396).
If that pull request is merged, this layer becomes unnecessary.

## Why a hook, not a package copy

Until 2026-12-01 this layer was a full copy of the `reachy_mini` package
(v1.10.0 plus the fix) placed first on `PYTHONPATH`. When the robot updated to
1.15.1, that copy kept the daemon on 1.10.0 code while it reported 1.15.1. The
hook wraps ten existing methods and leaves the rest of the installed daemon in
force. Package copies are no longer allowed in this catalog (see
`tests/test_catalog.py`), and the manager refuses them at startup and in
`verify`.

## What it wraps (daemon 1.15.1)

| Where | Wrapped | Change |
|---|---|---|
| `GstMediaServer` | `_build_ipc_branch` | buffer probe on the `unixfdsink` pad records each frame's capture time by buffer offset |
| `GstApp.AppSink` | `try_pull_sample` | on the face-tracker thread only, remembers the pulled frame's offset |
| `FaceTracker` | `_run`, `_process_detections`, `latest` | uses the capture time; drops frames whose capture time or head pose is unknown |
| `abstract` module | `look_at_image_pose` | during one synced `set_tracking_face` call, uses the frame-time head pose |
| `RobotBackend` | `enable_head_tracking`, `step_head_tracking`, `set_tracking_face`, `clear_tracking_aim` | creates the tracker with frame timing; keeps a 3 s head-pose history |

Frame-time mode only switches on while the camera probe is attached; otherwise
stock behavior runs unchanged. `apply()` refuses (and patches nothing) unless
the installed daemon version is listed in `COMPATIBLE_DAEMON_VERSIONS`, the
loaded `reachy_mini` is the installed package, and six stock source fragments
it depends on are still present.

## Tests

`tests/test_face_frame_sync.py` runs against the real installed daemon
classes; it skips on a daemon version the layer does not target. Run it with
an interpreter whose `reachy-mini` is 1.15.1 (the project `.venv` recipe is
still 1.10.0):

    uv venv /tmp/rm1151 --python 3.12
    uv pip install --python /tmp/rm1151/bin/python reachy-mini==1.15.1 scipy fastapi
    /tmp/rm1151/bin/python tests/test_face_frame_sync.py

GStreamer hangs at startup on macOS, so the camera probe and the AppSink
wrapper were checked on the robot's own GStreamer with standalone scripts
(test pattern only, daemon untouched) on 2026-12-01: the AppSink wrapper
intercepted every pull, `apply()` passed every compatibility check against the
robot's installed files, and the probe attached and recorded capture times.
