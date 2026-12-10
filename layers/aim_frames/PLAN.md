# aim-frames — plan and status

Design and the owner's decisions: `coordination/workstreams/face-and-body/aim-frames.md`
(workspace). This file tracks the layer's build.

## Step 1 — face aim, level aim, two relative frames (owner agreed 2026-12-09)

Built 2026-12-09, version `2026-12-09.1`. **Not in the catalog, not on the robot.**

- One frame for every head command, set with
  `POST /api/layers/aim-frames/settings {"frame": "absolute" | "centred" | "towards"}`
  (refused with 409 while the motors are off); `GET /api/layers/aim-frames/status`.
- Face aim = stock face tracking's own aim, remembered when stock clears it while
  tracking is on (pause, end of the hand-back); glides to the centre aim at 40°/s when
  tracking is switched off; reset at once when the motors are off.
- `towards`: app pose turned by the level aim (horizontal only). `centred`: app pose
  played around the face aim. Positions (lift, lean) are turned horizontally only.
- Frame changes cross-fade over 0.5 s. Daemon scripted moves (wake up, sleep, reset)
  switch to `absolute` at once, keeping the head where it is.
- A daemon move (goto) starts in the app's frame (the frame the app chose, even during
  the cross-fade).
- When stock tracking resumes after a pause, its new aim starts from the held face aim.

Supported daemons: 1.16.0 (robot) and Pollen's main of 2026-12-08 (`c0fa275a64`, the
next release). Not 1.15.1 (no `_quiesce_aim_sources`).

### Tests

`python tests/test_aim_frames.py`: 14 tests on the real stock tracking step and IK
entry of both daemons. Each key behaviour was checked by breaking it on purpose
(no seeding, stock aim on top, no cross-fade, no switch on scripted moves, move start
by cross-fade progress): the matching test fails.

### Simulator (`tools/sim_face_tracking`, `LAYER_STACK=1 AIM_FRAMES=1`,
`aim_frames_scenario.json`)

- Pollen main (has the capture-time fix #1396): every phase as designed. Frame switch
  then a nod: the head stays within 1° left-right while it nods. Pause: aim held at
  34°; resume: face found again at 0°. `centred`: neutral app = face aim; "20° left of
  the face" lands 20° left. Face lost: centre aim, app pose kept; sleep: `absolute`.
- 1.16.0 in the simulator: the head swings around the face after body turns and frame
  switches, also in `absolute` (stock). First blamed on the stale head pose of 1.16.0's
  tracker; **corrected 2026-12-09**: with face-frame-sync running in the simulator the swing
  stays. The head runs 7-9° ahead of its own target while the body turns: a movement
  problem, cause still to find (TASKS, simulator item).
- Found, not this layer: on Pollen main the face-loss return reaches about 55°/s
  (face-loss-return is not adapted to main yet; TASKS item 4).

### Found and fixed during step 1

- A goto started right after a frame switch swung the head sideways (19° in the test,
  about 10° in the simulator): its start was converted only once the cross-fade had
  begun. Now converted by the chosen frame.

## Step 2 — moves: hold, search, absolute moves played exactly (owner 2026-12-09)

Version `2026-12-09.2`. Cases and expected behaviour (17, written and approved before
building): workspace plan, "Step 2: cases and expected behaviour".

- A move is in progress while Pollen's `is_move_running` is true (gotos, recorded moves,
  emotions) or while `POST /api/layers/aim-frames/control` keeps being called (lease,
  `lease_s` 0.5 s). The move ends when the timed move finishes or the lease lapses.
- Relative frames: a face lost during a move is held until the move ends and for
  `search_s` (2.0 s) after it, by keeping stock's "face last seen" time from expiring
  (only while the face is not already lost). Then stock's own loss return runs
  (face-loss-return caps it at 40°/s on the robot).
- `absolute`: during a move, stock tracking is stopped as if the app had paused it
  (aim cleared, stock step skipped); afterwards it resumes as after a pause.
- `/settings` also takes `search_s` (0-10) and `lease_s` (0.1-5); `/status` reports the
  move, its reason, the lease and search time left, the hold and the absolute stop.
- Not yet decided (owner: later): which app movements use which mode, how apps send
  "I'm in control". With the layer on, every timed move in `absolute` (the default)
  now stops tracking for its duration.

### Tests

29 tests (15 new, one per case) on both daemons. Each new behaviour was broken on purpose
(no hold, no absolute stop, hold revives a lost face, search timed from the wrong
moment, lease ignored, scripted moves keep the lease): a test fails every time. Case 13
compares with stock directly: an app pausing, moving and resuming gives exactly the same
head as an absolute move with the layer.

### Simulator (`aim_frames_moves_scenario.json`, 1.16.0, robot's layers + face-frame-sync)

Expected, written before the run:
- S3, `absolute`, tracking at 35°, 2 s goto to "nod 10°, straight ahead": the head
  follows the goto (to the front, nodding), not pulled towards the face; status says
  tracking stopped. After: tracking resumes and turns back to the face, no jump.
- S1, `towards`, 4 s goto "nod 15°", face hidden 1 s in: the face aim stays at about 35°
  until the goto ends and for 2 s more (search time counting down), then returns to the
  front (40°/s at most); the nod stays.

Result (2026-12-09): both as expected.
- S3: tracking stopped for the 2 s goto; the head went from 32° to about 5° and nodded to
  10°, no pull towards the face. After: tracking resumed from there and turned back to the
  face, continuously but fast (about 90°/s): that is stock's speed when an app resumes
  after a pause (the unit test shows the layer gives exactly stock's resume).
- S1: face gone 1 s into the 4 s goto; aim held at 32.6° until the goto ended, then for
  2.0 s more (search time counted down to 0); then back to the front at about 36°/s; the
  15° nod stayed.
- Fixed after the run: the status said "face held" while the face was visible (renamed
  `face_loss_timer_paused`, which is what it is) and showed a search time after an
  absolute move (none now).

## Step 4 — per-command mode and "I'm in control" (2026-12-10)

Cases, expected behaviour and results: workspace plan
`coordination/workstreams/face-and-body/aim-frames.md`, section "Step 4". Fields
`frame` and `in_control` next to Pollen's `type`, read from the raw message on `/ws/sdk`
and WebRTC just before Pollen's reader drops them, applied when Pollen's command
processing starts on that same command. The settings route's `frame` is now the default
for commands without one. Built, 47 tests on both daemons, simulator as expected.

## Next steps (from the workspace plan)

3. Done as its own layer, `head-envelope`.
4. Done (above).
5. Robot (catalog entry, manager), owner decides.
