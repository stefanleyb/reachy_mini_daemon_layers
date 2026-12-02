"""Startup verifier for the face frame-synchronization hook.

Run by the layer manager with the daemon's effective PYTHONPATH and hook list,
so the bootstrap applies (or refuses) the hook exactly as it does in the
daemon. Checks that every wrapper is installed at this version and that
``reachy_mini`` is the installed package, not a shadowing copy.
"""

from __future__ import annotations

import json

import face_frame_sync as sync


def main() -> None:
    if not sync.is_applied():
        raise SystemExit("face-frame-sync hook is not applied")
    expected = {
        "_build_ipc_branch", "try_pull_sample", "_run", "_process_detections",
        "latest", "look_at_image_pose", "enable_head_tracking",
        "step_head_tracking", "set_tracking_face", "clear_tracking_aim",
    }
    patched = sync.patched_attributes()
    names = {name for _, name in patched}
    if names != expected:
        raise SystemExit(f"face-frame-sync patched {sorted(names)}, expected {sorted(expected)}")
    for owner, name in patched:
        marker = getattr(getattr(owner, name), "__face_frame_sync__", None)
        if marker != sync.VERSION:
            raise SystemExit(f"face-frame-sync wrapper {name} is missing or has the wrong version")
    print(json.dumps({"applied": True, "version": sync.VERSION, "wrappers": sorted(names)}))


if __name__ == "__main__":
    main()
