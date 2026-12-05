# Face-the-Person Layer — Design (not built)

Step 1 of `coordination/workstreams/face-and-body/attention-architecture.md`.
Owner decision, 2026-12-03: "face a person when interacting with them", not
"track the face".

## Behaviour

A **separate tool**, alongside the stock face tracking, which stays intact
and available (owner decision, 2026-12-04). When "face the person" is on,
the robot turns **in the horizontal plane** to face the tracked person. The app keeps full control of pitch,
roll, height and expressions; its poses are turned to face the person. The
body follows the head with the accepted two-zone controller (separate
layer, `body_following`).

## Facts it relies on (daemon 1.15.1, checked 2026-12-04)

- `set_tracking_face` turns each detection into a world-frame target pose;
  with face-frame-sync it uses the head pose at the frame's capture time, so
  the person's direction is correct even while the head is moving
  expressively.
- The app's head pose (`target_head_pose`) is world-frame and authored
  around the neutral front pose (Conversation app: breathing, emotions,
  gestures).
- Control tick: measure, `step_head_tracking`, then
  `update_target_head_joints_from_ik(target_head_pose, target_body_yaw)`,
  which blends the tracking aim in by weight.
- Automatic body yaw changes the body only when head-to-body yaw would exceed
  65° (tested with the real kinematics: below 65° the requested body angle is
  kept exactly). It stays on as a safety net.
- Camera field of view: about 87° horizontal; vertical about 56° at the
  default 16:9 resolution (computed from the camera constants, not measured).
  A face more than about ±28° above or below the camera axis is out of view.

## Activation (owner decision, 2026-12-04)

- The layer adds its own routes to the daemon API, under
  `/api/layers/face-person/` (`enable`, `disable`, `status`), attached in
  `create_app` without touching existing routes.
- Internally, "enable" starts the stock face detector (through the stock
  tracking path) but the layer applies an azimuth turn instead of the stock
  face aim. Enabling stock face tracking switches back to it; the last
  request wins.
- The Conversation app uses it **without modification** through a custom
  tool in its external tools folder (`external_content/external_tools/`),
  calling the local route, so the voice model can choose between "track my
  face" and "face me". The app then never pauses tracking or anchors
  emotions itself; all its poses are turned towards the person, so the
  pass-through rule below only matters if stock tracking is used at the
  same time.

## Design

1. **Azimuth observation.** Wrap `set_tracking_face`: after the stock method
   computes the target pose for a detected face, take its horizontal
   direction (yaw of the forward axis) as the person's azimuth, timestamped.
   Stock detection, face selection and frame-sync are reused unchanged.
2. **Soft azimuth target** (in `step_head_tracking`, after the stock step):
   - keep a target azimuth; re-aim only when the observed azimuth differs by
     more than a **tolerance**; small movements of the person are ignored;
   - a re-aim is a smooth minimum-jerk move whose duration grows with the
     angle;
   - **held, never erased**: app pauses, face loss and expressions do not
     clear it.
3. **Composition** (wrap `update_target_head_joints_from_ik`):
   `head = Rz(azimuth) · app_pose` (rotation and translation turned about
   the vertical axis), and the stock aim blend is skipped for that call. A
   nod stays a nod in any direction; pitch and roll stay the app's.
4. **App pauses: pass-through.** When an app pauses tracking (weight 0), it
   takes full control with absolute poses. The Conversation app then
   anchors expressions on the measured head pose, which already includes the
   azimuth; turning those poses again would double the angle. So at weight 0
   the layer passes the app's pose through unchanged, keeping its azimuth
   held. Transitions stay continuous: the app's anchor is the current turned
   pose, and on resume the app's neutral-relative pose turned by the same
   azimuth gives the same direction.
5. **Tracking off:** the azimuth eases back to 0 (the robot's front), so the
   head returns to where the app expects it.
6. **Limits:** the azimuth is clamped to the reachable range (body clamp plus
   head-to-body margin).

## Choices for the owner

| Choice | Decision (owner, 2026-12-04) |
|---|---|
| Tolerance before re-aiming | 6° (it is what makes this "overall direction" rather than tracking: without it the robot re-aims on every head shift and on the detector's 1-2° jitter) |
| Re-aim speed | minimum-jerk, 0.4 s + angle / 180°/s, to be tried |
| Person lost | hold the last direction; no ease to front |
| Pitch | app only; no "keep in view" correction for now |
| Body | separate `body_following` layer, driven by measured head and body yaw as in the accepted app |
| face-loss-return | stays enabled: it still serves stock face tracking, and has nothing to act on in this mode |

## Known limits

- `sweep_look` and `move_head left/right` become relative to the person
  (+160° clamped, -80°, then back to the person in the owner's example).
  Fixed only by attention scan or control leases (step 2).
- Single tracked person (stock face selection).
- During an app pause, unanchored moves (e.g. breathing, if it starts
  mid-reply) still play around the robot's front, as today.

## Tests

- Offline, against the real 1.15.1 classes: azimuth extraction; tolerance
  and re-aim trajectory; hold through pause, loss and expressions; weight-0
  pass-through; composition keeps pitch and roll; ease to 0 when tracking
  stops; continuity at pause and resume.
- Robot, with the Conversation app and the 2026-12-03 recorder: during
  emotions the head's yaw stays within about ±10° of the person; no
  front-drop at the end of a turn; the body follows; control-loop rate
  unchanged.
