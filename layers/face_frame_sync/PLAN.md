# Face Frame-Synchronization Layer Plan

- 2026-12-09: also runs in the MuJoCo simulator on 1.16.0 (`tools/sim_face_tracking`, `FRAME_SYNC=1`):
  this exact file, unchanged; the launcher skips only the installed-version check and uses the
  simulator's measured camera delay (44 ms) instead of the robot's 12 ms.

- 2026-12-09.1: accepts daemon 1.16.0 too (only the version list changed; every
  function it wraps or checks is unchanged in 1.16.0). Its tests now run once per
  daemon version, exported from git, instead of skipping unless the installed
  daemon is 1.15.1.
- Catalog version before: `2026-12-02.1` (wrappers now keep other layers' markers), hook form, checked against daemon 1.15.1
  only. Replaces the `08d9e40ca` package overlay (kept as the legacy path so
  the manager recognises and removes it from `PYTHONPATH`).
- Offline: 31 tests against real 1.15.1 classes, mutation-checked. Robot:
  GStreamer pieces checked with standalone scripts. **Not yet hardware-accepted
  as a running daemon layer** — see the rollout in the layer manager's PLAN.
- Next: update PR #1396 for 1.15.1 (the commit applies with three trivial
  conflicts). If merged upstream, retire this layer.
- On a daemon update: re-run the tests under the new version, review any
  refused source fragment, then add the version to the catalog.
- Do not add body-following or residual-motion behavior to this layer.
