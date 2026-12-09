# Body catch-up — Plan

**Status (2026-12-08): 2026-12-08.1 enabled on the robot and owner-approved (2026-12-08).** Branch `feat/face-tracking-body-catch-up`.

## What it is

An option of face tracking: while Pollen's face tracking runs, the body turns
to catch up with the head, so the robot ends up facing the person. Taken out of
the shelved `turn-towards-person` layer, behaviour unchanged (2026-12-08.6):

- Input: the horizontal direction of stock tracking's own head aim.
- Zone A: once the head has stayed more than 15° to one side for the delay
  (`body_delay_s`, default 1.5 s, live 0.5-4 s), one calm 1.5 s turn of the
  body; it waits while the head is already coming back towards the body (3°).
- Zone B: beyond 40° head-to-body, the body follows at once to 38°.
- The body offset is added to whatever body angle the app or an animation asks
  for; daemon moves (emotions, wake, sleep) start from where the body is.
- Tracking off: the offset eases back to 0 (1.5 s). Motors off: 0 at once.
- Option: `enabled` (default on, as today), live through
  `GET/POST /api/layers/body-catch-up/{status,settings}`.

## Requires (enforced by the layer manager)

- `body-motor-igain`: without the integral gain the body stops 2-8° short
  (measured 2026-09); its ±120° clamp also bounds the body.
- `face-loss-return`: limits the head's return to the front after a face loss
  to 40°/s. With the body following, a fast swing back is a collision risk
  (owner, 2026-12-08). **Must be explained clearly in any proposal to Pollen.**

## Steps

1. [x] Layer manager: `requires` in the catalog; a set that misses a required
   layer is refused before any change (also disabling a required layer alone).
2. [x] Built from `turn-towards-person` 2026-12-08.6, body parts only (`bcu_core.py`, `bcu_body_controller.py` copied); order 40.
3. [x] Catalog entry (requires the two layers); manager install and live `/status` verify.
4. [x] Offline tests (`tests/test_body_catch_up.py`): 11 core, 13 hook tests on each of 1.15.1 and #1619.
5. [x] Robot: same body behaviour as today with "track my face". Done 2026-12-08: owner "very good"; 3 min recorded, 0 errors.

## Proposal to Pollen (later; owner, 2026-12-08)

Today the option is a layer setting (`enabled`, on by default), because the
face-tracking call belongs to Pollen's SDK, message format and daemon. The
clean form is an option of the call itself, carried through all three, e.g.
`start_head_tracking(weight, follow_with_body=True)`. Proposal = an issue (not
a PR) with a short video (tracking with the body off, then on), how it works,
and the two requirements: the integral gain on the body motor (otherwise it
stops 2-8° short; ±120° clamp) and the slow return to the front after a face
loss (otherwise a collision risk with the body following). Owner reviews any
text before it is posted.

### Proposal work started (owner, 2026-12-08, video recorded)

Owner's message, to carry in the texts:
- Two parts of the movement: (1) "shoulders follow the head" past an angle,
  much earlier than Pollen's automatic body yaw (65°), so the pose looks
  natural and not "painful" (Zone B: the pain border); (2) after a while the
  neck torsion becomes uncomfortable, so Reachy re-centres, which also says
  "I'm fully centred on you now" (Zone A: the discomfort zone, with a delay).
- The values were chosen by testing and "looked good to me"; not claimed best
  for every robot or taste.
- It relies on three overrides: a slower return to the front after a face
  loss (safety: the body follows much larger angles); the body motor's
  integral gain (the body rarely reached its target without it); a stricter
  body angle limit (the integral gain jammed at very large angles).
- Why in the daemon and not in an app: (to argue in the issue).

Steps:
1. [x] No existing issue asks for this; related: #1479 (body motor limit cycle
   with P=200, I=0). Facts: automatic body yaw at 65° (`max_relative_yaw`),
   body motor P=200/I=0/D=0 in `hardware_config.yaml`.
2. [x] Issue posted 2026-12-08 (owner-reviewed): **#1637** "Face tracking: let
   the body turn towards the person, not only the head" (text in
   `ISSUE_DRAFT.md`). Owner adds the video in a comment. Asks whether the
   direction suits them before the PR.
3. [x] PR plan (owner, 2026-12-08):
   - Base: Pollen's main (c0fa275a64 or newer), in a new worktree
     `upstream/reachy_mini_body_follow`, branch `feat/face-tracking-follow-with-body`.
   - Scope: the option `follow_with_body` all the way: SDK
     `start_head_tracking(weight, follow_with_body=None)` (None keeps the
     current choice), `SetHeadTrackingCmd` and the REST enable request, the
     daemon's enable; off by default. The two zones as one settings object
     (defaults: 15°, 1.5 s, 1.5 s calm turn, 40° / 38°). The body logic as a
     daemon module (the layer's controller, cleaned for Pollen's style). The
     body offset added before IK; daemon moves start from the measured body.
     The slower return to the front after a face loss (40°/s), only while
     the body follows (safety requirement of the option).
   - Described, not changed: the body motor's integral gain and the stricter
     body limit (Pollen's tuning; linked to #1479).
   - Tests: Pollen's style (pytest, fakes), targeted files only (never the
     whole suite while the robot is reachable: it plays sounds).
   - Robot check tomorrow (owner): the PR branch on the robot through the
     test tool's safe daemon swap; then open as a DRAFT linked from #1637.
     PR text inspirational, owner reviews first.
4. [~] Built offline 2026-12-08: worktree `upstream/reachy_mini_body_follow`,
   branch `feat/face-tracking-follow-with-body` (19fd065b68 on Pollen main
   c0fa275a64, local only): `body_follow.py` (compact port of the layer's
   logic), option through SDK, protocol, commands, REST; offset before IK;
   goto start; 40°/s loss return while following. 11 new tests, 61 passed
   with the tracking suites; ruff/mypy clean. PR text: `PR_DRAFT.md`.
   **Next (tomorrow, owner):** robot check through the A/B tool's safe daemon
   swap, add results, owner reviews the text, push, open as DRAFT.

### Robot check of the PR (2026-12-09, owner)

The PR runs on Pollen's main (has #1396 timing, #1619, #1610 lens, #1611 gaze),
through the A/B tool's safe daemon swap. Owner: the test must be comparable
with today's robot, so the test daemon also gets the **body motor hold**
(body-motor-igain: I=25 + ±120°), test-only, not in the PR.
1. [x] Checked offline: the body-motor-igain hook installs on the PR's code (3 hooks, clamp 120°).
2. [x] Capture-time tool: optional extra hooks for the test daemon
   (`CTT_EXTRA_HOOKS`), with tests; plan entry in the tool first.
3. [~] Built: A = Pollen main c0fa275a64, B = PR 19fd065b68, extra = body_motor_igain; deploy and start B with the motor hold.
4. [x] Wake, owner confirms head clear, tracking with follow_with_body=True;
   owner moves around; record. Follow speed stays Pollen's 0.15 (noted).
5. [x] Stopped; normal daemon and six layers back and verified.
   **Result (2026-12-09 09:5x, 3 min):** owner "it feels very good"; 0 errors,
   face seen 97%, body -87..+135°, median head-body gap 14.9° (layer: 8.6°).
   **Finding: the body was commanded to 135° for 3.6 s**, beyond the motor
   hold's 120° bound (no jam; reach about +150°). Cause: in the PR the offset
   is added inside the IK method, after the layer's input clamp, and on main
   IK writes `target_head_joint_positions` directly, bypassing the layer's
   joint clamp (`set_target_head_joint_positions`). Not the case on 1.15.1
   with our layers (body-catch-up adds the offset before the clamp).
6. [x] Proposed a maximum body angle in the PR: **owner declined (2026-12-09)**,
   a separate topic; no limit in the PR.
7. [ ] For the release adaptation of body-motor-igain: its joint-level bound
   must also cover IK's direct write of the joint targets.

### Before opening the draft PR (owner, 2026-12-09)

Review found: no docs, no JS SDK parity, PR text without robot results.
Owner: **no docs and no SDK changes for now.** PR text: add the robot results,
the AI-box note (agent-produced; owner ran it on the robot, has not reviewed
the code), the simulator and settings notes, and a few words that the zones,
delays, speed and limits were tuned together over many test sessions.
- [x] PR text updated with the owner's edits (several sessions, ±120° sentence, docs/SDK not changed).
- [x] Simulator test (owner: for every PR from now on; results flagged as a
  slightly modified simulation) — done 2026-12-09: body still at 10°, calm turn
  to 30° at 35°, follows to 92° at 95°, back to 0°, folds straight: the PR's code (capture tool build B) in
  `tools/sim_face_tracking`, with its workarounds (tracking step, headless
  camera) plus a call to `step_body_follow` after the tracking step; a
  scenario that starts tracking with `follow_with_body: true` and walks the
  portrait to the sides; record head, body, face.
- [x] **Draft PR #1639 opened 2026-12-09** (fork branch feat/face-tracking-follow-with-body, one commit 7a8d653f66 on main c0fa275a64; description = PR_DRAFT.md, closes #1637).

### Change before opening (owner, 2026-12-09): follow only during tracking, never on top of a body command

Facts checked: the daemon pauses tracking only for sleep and the reset moves
(not for goto or daemon emotions); the Conversation app pauses it only while
speaking with a face; its emotions are its own set_target stream, played with
tracking on. Pollen's 65°/160° automatic body yaw is a limit inside IK, applied
to every command, never paused.

Agreed design (owner):
- Body following runs only while face tracking is on and active (weight > 0).
- It stops as soon as anything asks the body to move: a daemon move (emotion,
  goto, wake, sleep) or **a change of the client's body target** (the
  Conversation app sends its body target 100 times a second, so "asks to
  move" means "the target changes"; threshold 0.5°). The command then
  applies exactly as sent, nothing added: the app decides whether its
  movement is centred.
- It resumes calmly once body commands have stopped for 1.5 s (the discomfort
  delay); the first action after a resume is a calm turn, even past the pain
  border, so nothing snaps.
- Daemon moves: the offset is folded into the body target when the move
  starts (no jump between the fold and the move's first frame; the move then
  owns the body). Client target change: the offset is dropped (the client's
  new command applies as sent). goto_target stays stock.
- Pollen's 65°/160° limit stays underneath, unchanged.
- No "moves play around the person" behaviour, no such claim in the text.

Steps:
- [x] Code: 7a8d653f66 (one commit, local): moves fold the offset, client
  target change drops it, 1.5 s quiet, calm first action, pause holds
  (agent's choice, flagged to the owner), commands pass the option only when set.
- [x] Tests: 18 body-follow tests; 272 passed with Pollen's move and tracking
  tests; simulator with a goto (head straight, body 0) in the middle: no jump,
  goto applied (body limited by Pollen's 65°), quiet then calm resume.
- [ ] PR text: remove "These values are not guesses" and the "where it lives"
  claims; the owner's simulator sentence; short sentences, one idea each;
  describe the stop/resume rules. Owner reviews.

### Robot check of the updated PR (owner, 2026-12-09 afternoon)

Owner: before anything else, check end to end that the changes (moves and
body commands) did not change the movement on face tracking only. Same
procedure as the morning check: variant B = 7a8d653f66 with the motor hold,
safe daemon swap, wake, owner confirms head clear, tracking with
follow_with_body=True, 3 min recorded; compare with the morning (median
head-body gap, body range, turns) and the owner's impression. Pause question
(hold or ease back) stays open for a later Conversation app session.
- [x] Done (10:45-10:50): owner "it works well, I confirm it". 3 min, 0 errors,
  face seen 87%, body -67..+106°, median head-body gap 5.3°; the client's
  body target stayed 0 (the new stop/resume rules never triggered, as
  expected with face tracking only). Robot back on 1.15.1 + six layers,
  verified.

### Conversation app session with the PR (owner, 2026-12-09)

Agreed plan: PR code (7a8d653f66) + motor hold via the safe swap (not the
normal body-catch-up layer, which still adds its offset on top of app
emotions). Compatibility checked: shared messages unchanged except our field;
the app (1.3.0) will load the newer SDK from the test daemon's environment.
Option switched on before the app starts (enable with follow_with_body, then
disable: the choice is kept). Owner starts the app, talks ~5 min (chat, an
emotion, look around, walk to the side while it speaks). Record head, body,
client body target, face. Answers the open pause question by watching.
- [x] Done (11:20-11:28; owner: "5 minutes is too long", "it feels dangerous").
  Findings: when the conversation begins the robot snaps back towards 0° at
  high speed (the app taking control while speaking; its known weakness since
  2026-12-02). The "client command applies as sent" rule made it worse: body
  following at 42°, the app's first small body change (3°) dropped the offset
  at once and the body swung to ~0° at full motor speed while the head stayed
  elsewhere: a strange, risky angle. `sweep_look` commanded the body up to
  212°; capped at ~120° (motor hold clamp) and kept near the head by the 65°
  rule; following stayed out of it. Robot stopped safely, back on 1.15.1.
- Owner (2026-12-09): **not compatible with the current Conversation app**;
  making it compatible needs deeper refactoring: the daemon should receive
  relative and absolute commands (possibly per axis: absolute vertically,
  relative horizontally), with strong protection of the physical limits for
  relative ones. From a live stream of targets the daemon cannot tell whether
  "+20°" with the head at +30° means "go to 20°" or "go to 50°". Not specific
  to body following, made much more visible by it. Stated in the PR text.
  Next app sessions: 1-2 minutes, one situation at a time. PR not opened yet.
