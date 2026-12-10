# head-envelope: keep every head position inside what the robot can reach

Owner decisions (2026-12-10):
- applies to **every** movement (moves, emotions, face tracking, aim-frames, speech
  wobble, apps' targets, buggy apps);
- simple first: **the closest reachable position**, no soft band (it may come later
  if arrivals at the edge look harsh on the robot);
- when a request is out of reach: **give up height and offsets first, keep the tilts
  and turns**, as Placo did when Pollen designed the emotions;
- **as efficient as possible**.

Research and numbers: `coordination/workstreams/face-and-body/aim-frames.md`, section
"Step 3", and the tool `tools/head_envelope`.

## What the layer does

The zone is Pollen's own: a position is reachable when the daemon's analytical
kinematics gives an answer (no "IK error") and all six head motors stay within the
stops in Pollen's `hardware_config.yaml` (the limits flashed into the motors; same
numbers as the simulator model, checked at start).

Where: the kinematics' `ik` call. Every head position the daemon plays goes through
it, already composed (move + face-tracking blend + aim-frames + speech wobble), just
before the motors. One wrapper protects everything, on the robot and in the simulator.

1. **Fast path (almost always):** stock computes the motor angles as usual; the layer
   only checks them against the six stops. Result identical to stock.
2. **Out of reach:** the layer looks for the closest reachable position along the
   agreed order, each by halving the distance (12 steps, about 0.01° or 0.01 mm):
   a. bring the head's offsets (height, forward/back, sideways) towards neutral,
      tilts and turn untouched;
   b. if offsets at neutral are not enough: reduce the tilt (up/down and sideways
      together, in the same direction), turn untouched;
   c. if still not enough (only possible with automatic body turn switched off):
      bring the turn towards the body.
   If nothing works (should not happen), the stock behaviour is kept (IK error, head
   holds its previous position).

Not covered (v1): direct motor-angle commands (`set_target_head_joint_positions`,
expert tools only); each motor's own firmware stop still applies to those. The Placo
engine is left alone (it already finds the closest position itself).

Status: `GET /api/layers/head-envelope/status`: calls, corrections (by step), the last
correction (requested and played), time spent in corrections.

## Cases and expected behaviour (written and approved by me before building, owner rule)

| # | Case | Expected |
|---|---|---|
| 1 | Reachable position (neutral, wake-up roll 20°, nod 20°, turn 40°) | Motor angles identical to stock, bit for bit; no correction counted |
| 2 | Every frame of Pollen's dances and of the emotions that stay inside (if the libraries are on disk) | Identical to stock, bit for bit |
| 3 | Too high, no rotation (raised 30 mm) | Reachable; rotation unchanged; offsets in the same direction, reduced; at the edge (a hair further is unreachable) |
| 4 | Raised 20 mm with tilt and turn (frames of `cheerful1`) | Reachable; tilts and turn unchanged (≤ 0.01°); only offsets reduced |
| 5 | Tilt beyond the stops (60° down, no offset) | Reachable; turn unchanged; tilt reduced in the same direction, to the edge (about 48°) |
| 6 | Tilt plus turn beyond (40° down + 60° turn, automatic body turn on) | Turn unchanged; tilt reduced to the edge |
| 7 | Automatic body turn off, head turned 150° with body at 0 | Tilt untouched (none); turn brought towards the body, to the edge (about 102°) |
| 8 | Nonsense request (offset of 1 m, or NaN-free extreme rotation) | Valid motor angles within the stops; no error raised |
| 9 | Closest along the rule | For every correction: the kept fraction is maximal (a hair more is unreachable), within 0.05 mm / 0.05° |
| 10 | Continuity | Raising the head from 0 to 40 mm with a 20° tilt: motor angles change smoothly, no jump |
| 11 | Through the daemon's real code (`update_target_head_joints_from_ik`) | Out-of-reach poses no longer raise "IK error"; targets within the stops; reachable ones identical to stock |
| 12 | Composed with the speech wobble pushing beyond | The composed position (not the raw move) is protected |
| 13 | Speed | Fast path adds a few microseconds per step on the Mac; a correction stays under 1 ms on the Mac |
| 14 | Status route | Counts calls and corrections by step; last correction shows requested and played |
| 15 | Placo engine | Not wrapped; behaviour unchanged |
| 16 | Motor ranges | Read from Pollen's config; a mismatch with the simulator model, or an unknown daemon shape, makes the layer refuse to start |
| 17 | Revert | Stock `ik` restored exactly |

Simulator (expected before running): stock 1.16.0 + this layer, play `cheerful1` and
`amazed1`: zero "IK error" warnings for both; status shows corrections during
`cheerful1` (mostly step a), none during `amazed1`.

## Status

**Built 2026-12-10** (version `2026-12-10.1`), offline and in the simulator; not on the
robot, not in `layers.json` yet, not committed (branch `feat/aim-frames`).

- `tests/test_head_envelope.py`: 18 tests (one per case, plus "nothing reachable keeps
  stock"), all passing on daemon 1.16.0 and on Pollen's main (c0fa275a64), with the real
  kinematics. Case 2 runs every second frame of Pollen's current dances and emotions:
  inside the zone identical to stock bit for bit, outside always reachable.
- 11 deliberate breakages, all caught (fast path removed, NaN let through, one stop
  ignored, wrong order, too few halvings, turn towards the front, tilt direction lost,
  fallback changed, shape check skipped, model cross-check skipped, routes left after
  revert). Two were missed at first and got tests: the "nothing reachable" fallback and
  the shape check at start-up.
- Speed on the Mac: the fast path adds 0.8 µs to stock's 5.2 µs per step (checking the
  stops on plain floats: 0.4 µs, against 5 µs with numpy); a correction takes about
  95 µs (10 halvings). The status reports both the time taken and the layer's own
  processor time.
- Simulator (stock 1.16.0 + this layer, `HEAD_ENVELOPE=1`), as expected beforehand:
  `amazed1`, `cheerful1`, `understanding1`, `contempt1`, `yes1`: zero "IK error"
  (`cheerful1` gave 17 without the layer); 1001 corrections, all "offsets", none during
  `amazed1`. Processor time per correction 210 µs on average, 0.5 ms at most; the total
  time reached 5 ms once, waiting for the simulator's other threads (Python runs one
  thread at a time), not the layer's work.

Discoveries:
- A correction's total time includes waiting for the daemon's other threads; the
  layer's own processor time is the meaningful figure (now in the status).
- Pollen's IK returns NaN for impossible geometry; any comparison with NaN is false, so
  the plain-float check treats "no answer" as out of reach without a separate test.

Robot test (owner-approved 2026-12-10; robot offline, prepared, not done):
1. `deploy`, enable head-envelope with the six layers already on, restart the daemon
   without movement; the manager's verifier checks the wrapper, the route and the live
   status version (catalog entry: order 60, daemon 1.16.0 only).
2. Wake (AGENTS.md wake rule, owner confirms the head is clear), then
   `tools/head_envelope/robot_runs.py`: every dance and emotion in 7 runs of at most
   100 s of movement (owner: several small runs), with a check-in between runs.
   Expected: no "IK error" in the journal, no unresolved position, corrections only in
   the emotions that leave the zone, processor time per correction well under the 20 ms
   control step. Rehearsed in the simulator (run 2: as expected).

### Robot test, 2026-12-10 (daemon 1.16.0, with the six other layers)

Deployed with `manage.sh deploy`, enabled with `manage.sh enable head-envelope` (the
manager refuses to restart while the motors are on: the robot was put to sleep and its
motors switched off first). Woken per the AGENTS.md rule, owner confirmed the head clear.
`tools/head_envelope/robot_runs.py`, 11 runs under 2 minutes, owner watching.

- **All 106 Pollen moves played (19 dances, 87 emotions). 0 IK errors in the daemon journal
  (no freeze), 0 positions left unresolved.**
- 35 moves needed corrections (2,414 in all): exactly the 35 the offline measurement
  predicted (34 emotions + jackson_square); no move was corrected that the offline
  measurement found reachable. Most: yes_sad1 240, understanding1 227, sleep1 192.
- Cost on the robot (CM4): 0.85 ms per correction on average, 2.7 ms at most (simulator on
  the Mac: 0.2 ms). Only positions out of reach pay it; the check alone stays in microseconds.
- The robot's own `hardware_config.yaml` stops match the simulator model (layer check).

Discoveries:
- A recorded move ends on its last frame and the daemon holds it; `/api/move/running`
  empties when the motion ends, while the move's sound can still be playing. After run 1 the
  runner glides (1 s) to each move's first position, plays it, waits for its sound, glides
  back to centre, then pauses 2 s (owner).
- The Wi-Fi link dropped three times; once the robot went silent and restarted (cause
  unknown: the journal of that boot was not kept). After the restart all seven layers came
  back on their own. The runner now retries questions and can resume (`--start-at`).
- Owner felt some moments look "stuck". Likely the head held at the edge while consecutive
  frames are out of reach (closest reachable position). To check: play the same moves
  without the layer (owner request), compare durations and freezes.

## Faster corrections (owner 2026-12-10, after the robot runs): cases written and approved by me before building

Owner: speed up the search with simplifications that do not lower the quality. Three changes,
same order of steps (offsets, then tilt, then turn), same "always reachable" guarantee:

1. **Start from the previous answer.** Each step remembers the fraction it kept last time
   (for 0.2 s). The search tests that fraction and a small window around it first, and only
   falls back to the full halving search when the answer is outside the window.
2. **Close enough.** The search stops when the answer is known to within 1/64 of the distance
   instead of 1/1024 (built with 1/256, see below).
3. **Time limit.** After 1 ms, the search returns the best reachable position found so far.
   Every candidate it keeps has passed the reachability check, so the result stays safe.

| # | Case | Expected |
|---|---|---|
| 18 | Any out-of-reach position | The played position is reachable, and within 1/64 of the distance from the furthest reachable one along the same step |
| 19 | A move's frames in a row (cheerful1, confused1, yes_sad1 from the library) | Same step as before for every frame; kept fraction within 1/64 of the old search's; on average no more than 6 head calculations per correction (old: about 11 to 30) |
| 20 | Previous answer far from the new one (a new move starts) | Same result as without a previous answer (within 1/64) |
| 21 | Previous answer older than 0.2 s, or from another step | Not used |
| 22 | A slow head calculation (test: 0.4 ms each) | Returns within about 1 ms plus one calculation, reachable, counted as "cut short" in the status |
| 23 | Nothing reachable found yet when the 1 ms is up | Keeps searching until a reachable position is found (never returns an unreachable one), as before |
| 24 | Reachable position | Unchanged: no search, no hint stored |
| 25 | Speed on the Mac | Mean correction time at least 2x lower than version 2026-12-10.1 on the same frames |

Robot (owner decides): install during a sleep cycle, replay the 35 corrected moves, compare
the correction time (0.85 ms mean, 2.7 ms max before).

### Built 2026-12-10 (version 2026-12-10.2), offline; changes from the plan above

- **Precision 1/256, not 1/64.** 1/64 made neighbouring positions jump up to 2.4 degrees at the
  motors (old version: 0.91, which is the geometry itself). Owner: no loss of quality, so the
  coarsest precision that keeps the old smoothness: 1/256 (0.91 degree, identical; 1/128 gives
  1.11). The smoothness test keeps its old 1 degree bound; the "closest" tests now check to 1/256.
- **Window 1/64 around the previous answer** (1/16 planned): fastest of 1/16, 1/32, 1/64, 1/128.
- Results on 676 out-of-reach frames of cheerful1, confused1 and yes_sad1 (Mac): **5.1 head
  calculations per correction instead of 11, 43 us instead of 90 (2.1x faster)**, same step and
  same answer within 1/256 on every frame. 24 tests pass on 1.16.0 and main.

### Robot, faster version 2026-12-10.2 (35 corrected moves, 4 runs)

- Installed during a sleep cycle (`tools/head_envelope/safe_sleep.py`: motors off only once the
  head is confirmed asleep; Pollen's 1.16.0 sleep move already cuts the motors itself).
- 2,488 corrections, 0 IK errors, 0 unresolved; counts match the morning's.
- **Correction time on the robot: 0.50 ms mean (was 0.86), 1.18 ms CPU max (was 2.7)**;
  5.2 head calculations per correction.
- The 1 ms time limit stepped in on 69 corrections (2.8%). **Owner decision: keep it.** These
  positions were never meant to exist (they lie outside the space where movements take place),
  so a fast, approximate answer is fine; a time limit on a live calculation is fair. Owner saw
  nothing wrong in the movement. Make the limit configurable.
- Discovery: during corrected run 3 the robot went silent for 8 s (16:34:18 to 16:34:26), exactly
  when sad2's out-of-reach moments play (6.56 to 7.04 s into the move): sad2 showed 0 corrections
  (22 when replayed). Most likely the robot's computer paused: the move ran by the clock and
  skipped its end; the owner felt the robot "stuck". Not the layer (no work during the pause).
  Same afternoon: two full drops, one with a restart. The robot now keeps its logs across
  restarts (`/etc/systemd/journald.conf.d/90-keep-logs.conf`, 100 MB cap; Raspberry Pi OS keeps
  them in memory only by default) to diagnose the next one.

### Layer vs freezing, offline (2026-12-10, `tools/head_envelope/compare_freeze.py`, 35 moves)

- Distance to the asked position on out-of-reach frames: layer 0.0 degree and 3.2 mm on average
  (it lowers the head and keeps the angle); freeze (stock today) 5.3 degrees (up to 37) and 4.7 mm.
  cheerful1 is frozen for 132 of its 141 frames, understanding1 never moves.
- Biggest motor step between two frames (20 ms): freeze larger in 17 of 35 moves (up to 38
  degrees when the freeze ends); mostly equal elsewhere (the step is in Pollen's recording, e.g.
  reprimand2 42 degrees); the layer is larger in a few, clearest jackson_square 25.5 vs 13.7
  (the allowed height changes from 54% to 89% in one frame).
- **Owner: no smoothing of the correction (do not over-engineer).**

### Robot: cheerful1 WITHOUT the layer (2026-12-10, 17:30 GMT, stock 1.16.0 + other six layers)

- Expected (written before): head freezes, barely moves; IK errors; robot responsive after.
- Result: as expected. cheerful1 asks roll swings of +24/-25 degrees at z 20 mm, all out of
  reach; the head played roll -2 to -8, pitch 0 to 4, z 18 mm (small wobbles near the start
  pose). 5 `IK error` lines (the daemon prints at most one per second). Robot answered normally.
  Saved: tools/head_envelope/results/cheerful1-WITHOUT-layer.json.
- Found: robot_runs.py `--journal` counted 0 by mistake (Mac local time vs robot GMT); fixed
  (UTC). Correct count for 16:15-17:28 GMT with the layer on: 0 IK errors.
- Then: robot asleep; 2026-12-10.3 deployed and enabled (time limit 1 ms, settings route).

## Proposal to Pollen (owner decisions 2026-12-10)

- No layer publication. A DRAFT PR on pollen-robotics/reachy_mini, a proof of concept, related to
  #1449 (no separate issue or comment: #1449 already describes it; no PR implements it).
- Tone (owner): helpful and factual, no blame; say what happens, what we tried, what we achieved,
  what we doubt. The idea is Placo's (soft head target, hard joint limits), credited; ours is the
  simplified search and the speed choices (warm start, 1/256, 1 ms budget, fallback to best).
- Owner-approved description: coordination/workstreams/face-and-body/public-texts/PR_1657_closest_reachable_2026-12-10.md, in Pollen's
  template, with the usual AI note ("An agent produced this PR..." + Assisted-by).
- Checked: the Conversation app has no head-reach check (sends targets as they are).
- Next: write the change inside the daemon (AnalyticalKinematics), unit tests there, MuJoCo run
  (owner rule; flag if slightly modified), then the owner reviews before opening the draft PR.

### Daemon PR build (2026-12-10, branch feat/closest-reachable-head-pose on main 0c9b92ff47)

Built in upstream/reachy_mini_closest_reachable: new kinematics/closest_reachable.py, option
`closest_reachable=True` + `time_budget_s=0.001` on AnalyticalKinematics; ik() = stock solve, then
search only if unreachable. Unit tests: 12 new (14 with Pollen's kinematics tests), 5 mutations
caught; 139 passed in the IK-related mockup suites; ruff/format/mypy clean (only Pollen's own
.gitignore warning). No status/settings route in the PR (POC).

MuJoCo check, expected before running (unmodified simulator FIX_SIM_K=0, headless):
- Pollen main (control): cheerful1, understanding1, confused1, reprimand1, yes_sad1, jackson_square
  log `IK error` lines; cheerful1's roll barely changes (as on the robot).
- This branch: 0 `IK error`; cheerful1's roll swings visibly (about +-20 degrees); the log shows
  "Head target out of reach: playing the closest reachable pose".
- Result (unmodified MuJoCo, headless harness, FIX_SIM_K=0): as expected. main: IK error lines
  5/9/5/3/7/2, cheerful1 roll range 7 deg; branch: 0 IK error on all six, cheerful1 roll 39 deg,
  correction log lines present. Saved tools/head_envelope/results/SIMULATOR-pr-{main,branch}.json.
  PR description updated (sim table, tests). Not committed, not pushed: owner reviews first.
- Published 2026-12-10 (owner OK): commit 86bd7e402e pushed to stefanleyb/reachy_mini
  feat/closest-reachable-head-pose; DRAFT PR #1657 on pollen-robotics/reachy_mini ("Related to #1449").
