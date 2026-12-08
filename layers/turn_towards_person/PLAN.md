# Turn Towards the Person — Design

**Status (2026-12-08): version 2026-12-08.5 enabled on the robot (daemon 1.15.1).**
Robot session 2026-12-08 reworked the design with the owner: see "Current
design and plan (2026-12-08)" just below, which supersedes the older sections
where they differ (tolerance, re-aim, holding on loss).
Code: `turn_towards_person.py` (daemon hook and routes), `ttp_core.py` (senses,
estimate, aim, body centring), `ttp_body_controller.py` (Zone A / Zone B
controller; the layer is now the reference, owner 2026-12-08), `verify.py`. Tests:
`tests/test_turn_towards_person.py`, on the real stock methods of daemon 1.15.1
and of Pollen's #1619. Conversation app tool: `conversation_app/turn_towards_person.py`
(see "Conversation app tool"). Robot tests, in order: see "Tests".

## Current design and plan (2026-12-08)

Working rule (owner): update this plan first, then build, then update the
status here and add what testing reveals.

### Design now (owner decisions, robot session 2026-12-08)

- **Both head modes are Pollen's face tracking.** "Track my face" is stock.
  "Turn towards the person" uses the horizontal part of stock tracking's own
  head aim only (same detection, face selection, smoothing, speed and
  face-loss return); the head stays level (the app's pitch). No tolerance, no
  separate re-aim, no holding after a loss: removed as not part of face
  tracking. Rule: never add head behaviour that face tracking does not have;
  share its code.
- **Settings, live through `/settings`:** `pitch_trim_deg` (default 9°; Pollen
  15°, removed upstream in #1611), `follow_speed` (default 0.25; Pollen 0.15),
  `body_delay_s` (default 1.5 s, owner 2026-12-08; was 1 s), `body_centring`. `tolerance_deg` removed.
- **Body (face tracking):** follows the head's aim with Zone A / Zone B. Zone A
  now waits while the head is already coming back towards the body (3° margin).
- **Use:** turn-towards only when the app asks (for example while replying);
  "track my face" is the default after every restart.

### Status

| Item | Status |
|---|---|
| Safety fixes (wake gate, quiet restarts, live verify) | done, confirmed on the robot 2026-12-08 |
| Gaze 9° + speed 0.25 as defaults | done (2026-12-08.2), owner approved on the robot |
| Turn-towards = stock tracking, horizontal only; return to front on loss | done (2026-12-08.4), tried on the robot: responsive; loses a standing/close person often (level head + Pollen's "near the last face" check), accepted by the owner |
| Body: no turn towards a side the head is leaving | done (2026-12-08.5), robot-tested 2026-12-08, owner approved (see "Robot test: head coming back") |
| Body delay adjustable live; default 1.5 s | trial done, owner chose 1.5 s; default in 2026-12-08.6, tests pass; **deploy at the next sleep** (1.5 s already set live now) |
| A single stray sighting moves the body | owner: not an issue; no change |

### Robot test: head coming back (2026-12-08, track my face, body delay 1 s)

Owner moves around naturally for about 3 minutes, including some quick visits
to one side and back; status recorded 10 times a second. Look for:

- the fixed case: a quick visit to one side and back no longer turns the body
  towards the side being left;
- **side effects to rule out:**
  - a slow walk back towards the front delays or prevents a body turn the
    owner would expect;
  - pacing back and forth never lets the body settle (Zone B still acts
    beyond 40°);
  - after a face loss, the head's return to the front blocks the body's own
    return, or makes it late;
  - jitter near the 3° margin making the decision flicker.
- **Result (18:44-18:47, 3 min, 0 errors):** 28 calm body turns, 26 towards the
  owner; 2 small wrong-way moves (+6° stopped early, +8° then corrected), both
  from a reversal after the turn had started, which this condition cannot
  prevent. No blocked or late turn (never more than 1.5 s beyond 15° without a
  turn); pacing handled (Zone A and B); no flicker. Face loss not exercised.
- **Owner:** the wrong-way moves were not a problem; "the body really follows
  the head", never late or stuck. **Decision: keep as is**, no stop-on-reversal.

### Robot trial: body delay (2026-12-08, track my face)

Owner wants a longer delay to judge whether it is interesting. Live setting,
no restart: 2 s first (clearly different from 1 s), then back to 1 s or in
between as the owner asks. Recorded 10 times a second. Watch: does the body
feel calmer or late; Zone B (beyond 40°) still acts at once whatever the delay.
- 2 s (18:5x, 3 min, 0 errors): 10 calm turns (28 at 1 s), Zone B unchanged;
  not comparable by numbers (owner moved less). Owner asked to try 1.5 s.
- 1.5 s: owner "maybe 1.5 is better, I like it" (3 min recorded, 0 errors).
- **Decision (owner): 1.5 s, made the layer default** (version 2026-12-08.6):
  built and tested offline; deploy at the next sleep.

### Open items (to investigate, nothing built yet)

1. **Head tilts at the far sides** (owner observation 2026-12-08, track my
   face): far to one side the head tilts instead of turning, "pretty
   aggressive". Owner's hypothesis: tension when head and body are far apart;
   once the body has caught up, the head should be upright again (re-sending
   an upright pose might do it). **Measurement in progress (2026-12-08):**
   record the commanded and the measured head roll, head yaw and body yaw at
   10 Hz while the owner moves far to each side and stays; tells whether the
   tilt is commanded (by tracking) or happens in the motors, and whether it
   goes away once the body has caught up.
   **Diagnosed (2026-12-08, recording 18:5x, 10 Hz):** the tilt is
   *commanded*: forward kinematics of the commanded joints gives the same roll
   as measured (within a few degrees). It does **not** go away when the body
   catches up (body and head aligned at -101°, roll still 30-35°). Cause:
   Pollen's `look_at_world_pose` (1.15.1 and current main) uses the shortest
   rotation from straight ahead to the face direction; far to the side and
   looking up, that rotation tilts the head: roll ~ 12° at 100° yaw / 10° up,
   31° at 120° / 18° up (computed, matches the robot). Proposed fix (owner to
   decide): "turn, then look up" orientation (yaw then pitch, no roll), as a
   small separate layer on 1.15.1, and an issue to Pollen.
   **Owner decision (2026-12-08): leave it; no layer, no issue.** Closed.
   First step: record head roll and head-to-body yaw near the sides (status
   has no roll yet: add it to a recording), and read what stock tracking and
   the kinematics do there (face roll in the aim, head-to-body yaw limit,
   Pollen's 65° automatic body turn). Then propose.
2. **Head drifts outwards when the body starts turning** (owner observation
   2026-12-08): the body should turn under a head that stays on the person.
   **Measurement in progress (2026-12-08, track my face, body delay 1.5 s):**
   owner moves to one side and stays, several times; record at about 20 Hz the
   measured head pose and body yaw, the commanded joints, and the layer's aim
   and body offset. Look at the head's direction in the room during each calm
   body turn: does it leave the person (outwards) and come back, by how much,
   and is it commanded (aim or IK) or a motor lag.
   **Diagnosed (2026-12-08, 20 Hz recording, 11 body turns):** the *commanded*
   head stays on the person (within 1-2°) through every body turn; the
   *measured* head ends 4-10° beyond the person in the direction of the body
   turn and stays there until the next move. Cause: head motors stop short of
   their commanded positions once settled: motor 4 by +4..+9° after turns one
   way, motor 3 by -5..-9° (and motor 5 a few degrees) after turns the other
   way; the body motor (with our I-gain) stays within about 1°. Same
   mechanism as the body's undershoot before the I-gain layer. Stock tracking
   does not correct it: it commands the right direction but does not push the
   motors further when they stop short.
   Options (owner to decide, nothing built): (a) I-gain for the head motors,
   like the body (risk: six coupled motors, jams, heat; needs a careful,
   watched test and limits); (b) leave it; (c) correct in software from the
   measured head (outer loop), heavier and may oscillate.
   **Owner decision (2026-12-08): investigated; no fix needed for now.** Closed.
   (The motor errors come from the motors' own sensors vs their commands, not
   from the camera or our calculations; the person's computed direction stays
   steady through body turns.)
3. **Talk to Pollen about the body turn** (owner wish 2026-12-08): after items
   above and the robot checks, a short video, then an issue (not a PR) asking
   if they want it in face tracking; mention the I-gain dependency.
4. **Pollen release adaptation:** `pitch_trim_deg` must go (the constant no
   longer exists in main), camera-model retires, re-check every hook.

Decisions taken while building (2026-12-05):

- Daemon moves (`goto_target`, recorded moves, wake/sleep gotos) start from the
  measured pose, which already includes the turn and the body offset; the layer
  takes their start back to the app's frame, so they play around the aim with
  no jump, and a move ending at "body 0" ends on the aim.
- Going to sleep disables tracking, so aim and offset ease back to the front
  (1 s and 1.5 s) while the sleep move plays; motors off resets them at once.
- With stock face tracking, when Pollen's head gives the person up after a
  loss and returns to the front, the aim follows it to the front (the body too)
  and the old sighting is dropped; in "turn towards the person" the aim holds.
- A fresh stock tracking enable selects "track my face"; weight-only changes
  (the Conversation app's pause and resume) keep the chosen mode.
- Settings (tolerance, body centring) are kept in memory: they return to the
  defaults (4°, on) when the daemon restarts.
- Known limit: while the body offset is not zero, IK runs every tick, so a
  joint-space command (`set_head_joints`, `goto_joint_positions`) is overridden,
  as stock tracking already does while it is on.

Step 1 of `coordination/workstreams/face-and-body/attention-architecture.md`.
Owner decisions: "turn towards a person when interacting with them", not
"track the face" (2026-12-03); name "turn towards the person" (2026-12-05).

## Behaviour

One layer, installed once (owner decision, 2026-12-05), with a shared core
and two ways of moving the head:

```
Always running whenever the robot attends to someone (any tracking on):
  camera sighting → person estimate → aim → body centres on the aim

Head, as the app chooses:
  "track my face"           → Pollen's face tracking, unchanged
  "turn towards the person" → this layer's head turn towards the aim
```

- **Shared core.** Reads the person's direction from the stock tracker's
  target (it never changes how stock tracking moves the head), keeps the
  aim, and centres the body on it. It runs under both head modes, so the
  body centres on the person during stock face tracking too (owner,
  2026-12-05). Later senses (sound) plug into this core and serve both
  modes.
- **Head mode "turn towards the person".** A separate choice next to the
  stock face tracking, which stays intact and available (owner decision,
  2026-12-04). The robot turns **in the horizontal plane** towards the
  person; the app keeps full control of pitch, roll, height and
  expressions, and its poses are turned towards the person.
- **Tracking off** (neither mode): no aim; the aim and the body offset ease
  back to 0, and the robot is exactly stock.
- **Setting: body centring on/off**, on by default, for apps that drive the
  body themselves and for with/without comparisons.
- The body part was planned as a separate `body_following` layer; it is now
  part of this layer, and `../body_following/PLAN.md` holds its detailed
  notes (controller, daemon facts, comparison with the stock automatic body
  yaw).

## Words used here

- **Aim**: the horizontal direction, in the room, that the robot has decided
  to face. It changes rarely and smoothly. It is not where the head is right
  now: during an emotion the head can be far from the aim, and returns to it.
- **Observation**: one sighting of a person's direction from one sense, with
  its time and how precise it is.
- **Person estimate**: the current best belief of where the person is,
  combined from observations.

## Components (owner request, 2026-12-05)

Built as four separate parts with small interfaces, so that later senses and
decisions plug in without reworking step 1. Step 1 builds the simplest
version of each.

| Part | Step 1 | Later, without changing the other parts |
|---|---|---|
| **1. Observation sources** | camera only: the stock tracker's target, as a world azimuth | sound (direction of arrival, coarse), several faces, person identity |
| **2. Person estimate** | one person; the latest camera observation; held when the face is lost | combine sources by precision ("voice at 60°, face at 64°": trust the face); keep a voice-only person until a face confirms it |
| **3. Aim** | tolerance (configurable, default 4°), smooth re-aim, held, eased to the front when switched off | attention choices (who, glances, looking away while listening, Pollen's modes) |
| **4. Actuation** | head: app pose turned by the aim; body: centres on the aim | unchanged |

Interfaces, fixed now:

- An observation is `(source, time, world azimuth, precision in degrees,
  optional elevation, optional person id)`. Directions are **in the room
  (world frame) at the moment the sense captured them**, not relative to
  the head: the head moves, the room doesn't. Each source converts with the
  head pose at its own capture time (the camera already does, thanks to
  frame-sync / #1396; the microphones sit in the head, so a sound source
  will do the same with the head pose at the audio time).
- Precision is per observation, so the estimate can weigh a face (about
  1-2°) against a voice (tens of degrees) without special cases.
- The aim only reads the person estimate, never a sense directly. It can aim
  at a person no camera has seen yet (turn to a voice), and a later face
  observation just refines the estimate; the aim re-aims if the refinement
  exceeds the tolerance. Example: voice at 60° with no face in view → turn
  to 60° → the camera now sees a face at 64° → re-aim, as 4° reaches the
  tolerance.
- Actuation only reads the aim, so the head and the body never depend on
  which sense found the person.

## Facts it relies on (checked 2026-12-04 and 2026-12-05)

- Stock tracking turns each detection into a target in the room:
  1.15.1 keeps it as a 4×4 pose (`_tracking_target_pose`, set by
  `set_tracking_face`); Pollen's #1619 removes `set_tracking_face` and keeps
  it as angles (`_tracking_target_rpy`). Both are updated in or before
  `step_head_tracking`. With the frame-sync fix the target uses the head pose
  at the photo's capture time, so it is right while the head moves.
- After a sustained face loss, 1.15.1 resets the target to the front pose
  (face-loss-return): that is not a sighting and must not count as one.
- The app's head pose (`target_head_pose`) is in the room frame, around the
  front pose (Conversation app: breathing, emotions, gestures).
- Control tick: measure, `step_head_tracking`, then
  `update_target_head_joints_from_ik(target_head_pose, target_body_yaw)`,
  which blends the tracking aim in by weight.
- Automatic body yaw (stock, in the kinematics): changes the body only when
  head-to-body yaw would exceed 65° (body limit 160°); below that the
  requested body angle is kept exactly (tested with the real kinematics).
- Camera field of view: about 87° horizontal; about 56° vertical at the
  default 16:9 resolution (computed, not measured).

## Survives Pollen's #1619

The camera source reads the stock target **after** `step_head_tracking`
instead of wrapping `set_tracking_face`. One small adapter per daemon
version (1.15.1: forward axis of `_tracking_target_pose`; #1619: yaw of
`_tracking_target_rpy`), chosen at startup; the layer's version check
refuses an unknown version rather than guess. A new sighting is a target
change while a face is present; the reset to the front after a face loss is
ignored.

## Activation (owner decisions, 2026-12-04 and 2026-12-05)

- Own routes in the daemon API, under `/api/layers/turn-towards-person/`
  (`enable`, `disable`, `status`, and the body-centring setting), added in
  `create_app` without touching existing routes.
- "enable" selects the head mode "turn towards the person": it starts the
  stock face detector (through the stock tracking path), but the layer
  applies the aim instead of the stock face aim. Enabling stock face
  tracking switches back to Pollen's head behaviour; the last request wins.
  Body centring does not depend on this choice.
- The Conversation app uses it **without modification**, through a custom
  tool in its external tools folder (`external_content/external_tools/`)
  calling the local route, so the voice model can choose between "track my
  face" and "turn towards me".

## Head

1. **Composition** (wrapping `update_target_head_joints_from_ik`):
   `head = Rz(aim) · app_pose` (rotation and position turned about the
   vertical axis), and the stock face-aim blend is skipped for that call. A
   nod stays a nod in any direction; pitch and roll stay the app's.
2. **App pauses: pass-through.** When an app pauses tracking (weight 0) it
   takes full control with absolute poses; the Conversation app then anchors
   expressions on the measured head, which already includes the aim, so
   turning them again would double it. At weight 0 the app's pose passes
   through unchanged and the aim is held.
3. **Limits:** the aim is clamped to the reachable range (body clamp plus
   head-to-body margin).

## Body (owner decision, 2026-12-05)

The body **centres on the aim**, then lets apps and animations move it:

- The layer owns a **body offset** that moves smoothly towards the aim and
  is added to whatever body angle the app or animation asks for:
  `body = app_body + offset`. Once the offset has reached the aim, the layer
  does nothing more until the aim changes.
- Animations that move the body play **around** the aim, and finish aligned
  with it even if the centring has not finished: an app asking for "body
  centred" (0°) with the aim at 20° gets 20°; an emotion asking for 20°
  gets 40°. The centring and the animation simply add up, so where the
  animation ends is always "its own end + the aim".
- Result, in "turn towards the person" mode: head and body together are
  the app's whole pose turned towards the person; the body gets there more
  slowly than the head, as a person's does, and only once the aim is far
  enough off (Zone A below).
- **When and how the body moves is the accepted two-zone controller,
  unchanged** (owner decision, 2026-12-05): Zone A recentres calmly (aim at
  least 15° to one side for 1 s, body still: one 1.5 s min-jerk move); Zone B
  acts beyond 40° and keeps 38°. Its input is the aim instead of the measured
  head; its output moves the offset. So an aim change under 15° is covered
  by the head alone, as in the accepted app.
- The same body behaviour runs with stock face tracking too (owner,
  2026-12-05): it is the shared core, whichever head mode is chosen.
- Pollen's automatic body yaw (65°) stays on as the last-resort safety net.
- Detailed notes: `../body_following/PLAN.md`.

## Owner choices

| Choice | Decision |
|---|---|
| Tolerance before re-aiming | **removed 2026-12-08 (owner)**; was: configurable, default 4° (owner, 2026-12-05: 6° felt large; 3 or 4). Below about 3° the detector's 1-2° jitter may cause needless re-aims: try 3° on the robot |
| Re-aim speed | **removed 2026-12-08**: the head follows stock tracking's own easing (follow speed 0.25) |
| Person lost | **2026-12-08: return to the front like face tracking** (was: hold the last direction) |
| Pitch | app only; no "keep in view" correction for now (2026-12-04) |
| Structure | one layer: shared core (senses, estimate, aim, body) under both head modes; body-centring setting, on by default (2026-12-05) |
| Body | centres on the aim with the accepted Zone A / Zone B, unchanged; animations add on top; also with stock tracking; Pollen's 65° turn as safety net (2026-12-05) |
| Structure | separate senses / estimate / aim / actuation parts (2026-12-05) |
| face-loss-return | stays enabled: it serves stock tracking, and has nothing to act on in this mode (2026-12-04) |

## Safety points to check when building

- **Sleep and wake:** the daemon's own sleep and wake moves also pass
  through the body and head composition. The aim and offset must not apply
  to them (otherwise the robot would fold turned 20°); "disable", motors
  off and going to sleep bring them back to 0 first.
- **Tracking off / disable:** the aim eases back to 0 (the front), so head
  and body return to where the app expects them.
- The I-gain layer's ±120° body clamp stays applied after the offset is
  added.

## Known limits

- `sweep_look` and `move_head left/right` become relative to the person
  (owner's example: +160° clamped, -80°, then back to the person). Fixed
  only by attention scan or control leases (step 2).
- One tracked person (stock face selection), until the estimate grows.
- During an app pause, unanchored moves (e.g. breathing starting mid-reply)
  still play around the robot's front, as today.

## Tests

### Offline (done 2026-12-05, all passing)

Run with the upstream venv (`upstream/reachy_mini/.venv/bin/python`):

- `tests/test_turn_towards_person.py` — 9 core tests (aim tolerance and
  re-aim, release, Zone A / Zone B on the aim, controller copied verbatim)
  and 14 hook tests run on the real stock methods of **both** daemon 1.15.1
  and Pollen's #1619: track mode, turn mode keeps pitch, pause pass-through
  and resume, fresh stock enable selects "track my face", mode cross-fade,
  release on tracking off, motors off, person lost (turn holds, track returns
  to front), daemon moves around the aim, settings route, other layers'
  markers kept.
- `tests/test_turn_towards_person_tool.py` — 6 tests of the Conversation app
  tool, including loading through the app's own external-tool loader
  (needs the app clone in `upstream/reachy_mini_conversation_app`).
- `tests/test_catalog.py` and the other layer suites: unchanged, passing.

### Review fixes (2026-12-07, version 2026-12-07.1, offline only)

From `../../TECHNICAL_REVIEW_2026-12-07.md`:

- `/enable` refuses (409, nothing changed, tracking not started) unless the
  robot is awake as far as the daemon can tell: motors `enabled`, no move
  running (such as the wake-up motion), and the measured head higher than
  -22 mm (folded is -44 mm, awake about 0). This does not replace the
  operator's own look at the head before starting anything (AGENTS.md).
- An unreadable motor mode now counts as motors off (it counted as on).
- `/settings` validates the whole request before changing anything.
- Conversation tool: asks the layer first and starts tracking only if the
  layer accepted; a known-absent layer (404, or 503 "not running") falls
  back to stock tracking; a refusal is reported with its reason; a timeout
  or server error is checked against the live `/status` head mode and
  reported as a failure if not confirmed.
- The layer manager now checks this layer through its live `/status` route.
- Access: the routes stay on the daemon's network API like Pollen's own
  (moves, motors), with the same trust model: a trusted home network. The
  robot tests below call them from the Mac. Owner decision if this should
  change (local-only routes would need the tests to go through ssh).

Tests: 9 core + 20 hook tests on each of 1.15.1 and #1619, 11 tool tests.

### In the simulator (done 2026-12-05, all as planned)

Sections B, C and D below were rehearsed in Pollen's MuJoCo simulator with a
moving portrait (`tools/sim_face_tracking`, daemon 1.15.1 code, this layer):
small moves leave the body still, Zone A at 35°, Zone B on a fast walk to
95°, mode switch, tolerance, hold on loss, sleep while turned. One thing to
watch on the robot: on the fast walk the head overshot by about 10° before
settling. Not testable there: motors, real camera timing, the Conversation
app.

### On the robot, in this order

Do this **after** the #1396 capture-time test, and only with the owner
present. Each step says what to look at; stop at the first failure.
Robot asleep and motors off whenever a step changes the daemon.

**A. Install and check that nothing changes by itself**

1. Note the versions: daemon (`1.15.1` expected) and the Conversation app
   (Settings, or `pip show` in the apps venv). The tool needs app ≥ 1.0.1
   (checked: v1.0.1 to v1.3.0 share the same tool interface).
2. `../reachy_mini_layer_manager/manage.sh deploy` (copies files only; the
   daemon is not changed or restarted).
3. Motors off, then `manage.sh set body-motor-igain face-loss-return
   face-frame-sync turn-towards-person` (one restart, no motion).
   Expect: the manager's verify passes; the journal shows
   `enabled hook: turn_towards_person 2026-12-07.1`; `GET
   http://reachy-mini.local:8000/api/layers/turn-towards-person/status`
   answers with `"head_mode": "track my face"`, `"daemon_adapter": "pose"`.
4. Still asleep, motors off: `curl -X POST .../turn-towards-person/enable`
   must answer 409 ("motors are disabled ...") and nothing moves; status
   still says "track my face".
5. Wake the robot with tracking **off**: it wakes, moves and sleeps exactly
   as before; status shows aim 0 and body offset 0 throughout.

**B. Body centring with Pollen's face tracking ("track my face")**

6. Start face tracking (weight 1) with you sitting in front. Expect: head on
   your face, body still (aim within 15° of the front).
7. Move about 30° to one side and stay. Expect: the head follows at once;
   about 1 s later the body turns calmly (1.5 s) to face you (Zone A); status
   shows the body offset reaching the aim.
8. Small moves (under 15°): the body does not move; the head follows.
9. Move quickly by about 60°: the body starts at once and the head-to-body
   twist stays near 40° at most (Zone B), then the body finishes calmly.
10. Leave the camera's view: after about 2 s the head returns to the front and
   the body follows it back (Zone A); come back: it finds you again.

**C. "Turn towards the person" head mode (route by hand)**

11. `curl -X POST .../turn-towards-person/enable`. Expect: a smooth switch
    (0.5 s), head facing your direction, its tilt (pitch) still the app's.
12. Move by 2-3°: nothing (tolerance 4°). Move by 8-10°: one smooth re-aim.
13. Watch the status `sightings` and `aim_target_deg` for a minute sitting
    still: the aim should not wander. Then try `{"tolerance_deg": 3}` through
    `/settings` and compare; keep the better value.
14. Leave the view: the robot keeps facing where you were (held).
15. `/settings {"body_centring": false}`: the body eases back to the app's
    angle; `true` again: it centres again.
16. `curl -X POST .../disable`: smooth switch back to Pollen's tracking.

**D. Moves, pauses and sleep while turned**

17. Turned towards you at about 30°, play an emotion and a goto with
    "body 0" through the daemon API. Expect: no jump at the start; the move
    plays around your direction; the goto ends with the body facing you.
18. Pause tracking (weight 0), as the Conversation app does when it speaks:
    the head keeps its direction (no jump to the front, no double turn);
    resume (weight 1): the turn fades back in, mode unchanged.
19. Go to sleep while turned. Expect: aim and body ease back to the front
    while the sleep move plays; the robot folds up straight at the usual
    sleep pose; status shows aim 0, offset 0, motors off.
20. Wake again: nothing is turned.

**E. With the Conversation app**

21. Install the tool (see "Conversation app tool" below), enable
    `turn_towards_person` and disable `head_tracking` in the profile's
    Tools → Tool access; restart the app.
22. Say "turn towards me", "follow my face", "stop following me"; check the
    status route after each (`head_mode`, `tracking`).
23. Have a conversation with emotions, with the 2026-12-03 recorder on.
    Expect: during emotions the head's yaw stays within about ±10° of you; no
    drop to the front at the end of a turn; the body centres on you; the
    control loop rate is unchanged.

**F. Restart and removal**

24. Restart the daemon (through the manager, motors off): settings return to
    their defaults (4°, body centring on), mode "track my face".
25. `manage.sh disable turn-towards-person`: the robot is exactly stock
    again (status route gone).

## Conversation app tool

`conversation_app/turn_towards_person.py` is an external tool for Pollen's
Conversation app (pollen-robotics/reachy_mini_conversation_app, read at
v1.3.0 on 2026-12-05). One tool, `turn_towards_person`, with `mode` =
`turn_towards` | `track_face` | `stop`. It switches tracking through the app's
own movement manager (so the app's pause while speaking and its shutdown keep
working) and the head mode through the layer's routes. Without the layer,
"turn towards" falls back to face tracking and tells the model so. It
replaces the built-in `head_tracking` tool in a profile (the built-in one
cannot switch back from "turn towards", since tracking is already on).

Installing on the robot (to confirm there, step 21):

- The app reads `REACHY_MINI_EXTERNAL_TOOLS_DIRECTORY` once, at import, from
  the process environment or a `.env` found upward from its working folder;
  the instance `.env` loaded later does **not** refresh it. The daemon
  launches apps with a copy of its own environment and its working folder.
- So: copy the tool to a folder on the robot (e.g.
  `/home/pollen/conversation_app_tools/`), then put one line,
  `REACHY_MINI_EXTERNAL_TOOLS_DIRECTORY=/home/pollen/conversation_app_tools`,
  in a `.env` file in the daemon's working folder (check
  `systemctl show reachy-mini-daemon -p WorkingDirectory`; the app searches
  that folder and its parents). Owner decision, 2026-12-05: the settings file,
  not a daemon drop-in. On the robot, first check no `.env` already exists
  there (add the line to it rather than replace it). Any other app that
  searches for a `.env` the same way would also see this one harmless line.
- Then enable the tool for the profile in Tools → Tool access.
