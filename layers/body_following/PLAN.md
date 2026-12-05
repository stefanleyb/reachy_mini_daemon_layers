# Body-Following Layer Plan (design, not built)

Goal: move the body-following behavior of the accepted app
(`apps/reachy_mini_body_following`, v0.13.0) into the daemon, so every app
that uses daemon head tracking (the Conversation app first) gets it without
changes. Owner decision, 2026-12-02: the integration boundary is the daemon.

## Step 1 — what the app does (v0.13.0, read 2026-12-02)

- `controller.py` is pure logic (no robot I/O) and can move unchanged. Inputs
  per 50 Hz tick: measured head world yaw (present head pose), measured body
  yaw (joint 0), whether a body move is active. Outputs: `CalmGoto`
  (Zone A), `ImmediateSetTarget` (Zone B), `StopMove`.
- Zone A: two consecutive 0.5 s windows whose mean head-to-body separation
  exceeds 15° on the same side, with the body still (< 1°) → one min-jerk
  move of the body to the windows' mean head world yaw over 1.5 s. Stopped if
  new head motion makes it counterproductive.
- Zone B: separation above 40° → direct target leaving 38°, resent at most
  20 Hz and only on a ≥ 1° change.
- Execution: Zone A is a daemon goto task (body only), Zone B a `set_target`
  with a body angle. The app disables the daemon's automatic body yaw at start
  and restores it, then centres the body, on exit.

## Step 2 — how daemon 1.15.1 composes body yaw (read 2026-12-02)

- Control tick (`RobotBackend`, 50 Hz): measure joints → update the head pose
  model → `step_head_tracking()` → if `ik_required`,
  `update_target_head_joints_from_ik(target_head_pose, target_body_yaw)`.
- The client's body angle is one slot, `target_body_yaw`, overwritten by every
  `set_target(body_yaw=…)`. The Conversation app streams full poses, so it
  rewrites it continuously (0 when idle, the move's value during dances and
  emotions).
- Head tracking blends the tracking aim into the client's head pose (world
  frame) by weight; it never touches body yaw.
- **While any daemon move (goto, play) runs, every client `set_target`,
  `set_head_joints` and `set_body_yaw` is ignored** ("a move is currently
  running"). The app's Zone-A goto, ported as-is, would freeze the
  Conversation app's head and antenna stream for 1.5 s per correction.
- Automatic body yaw (on by default) is applied inside IK: it changes the
  body only when the head-to-body angle would exceed 65° (body limit 160°).

## Resulting design (proposed)

1. **Offset, not override:** commanded body yaw = the app's `target_body_yaw`
   + a follow offset owned by the layer, added in a wrapper of
   `update_target_head_joints_from_ik`, outside the I-gain wrapper so the
   ±120° clamp still bounds the sum. Apps keep full control of their own
   body moves; dances and emotions play around the followed direction.
2. **No daemon moves:** Zone A becomes an internal min-jerk trajectory of the
   offset over 1.5 s; Zone B a direct offset change. The controller and its
   parameters stay as accepted; only the executor changes.
3. **Controller runs in `step_head_tracking`**, after measurement, on the
   measured head world yaw and measured body yaw, like the app.
4. **Recentering comes for free:** after a sustained face loss the daemon
   returns the head to neutral, so the head-to-body separation grows and the
   body follows the head back to centre (rate-limited by face-loss-return).

## Decisions for the owner (step 3)

- When is following active: whenever daemon head tracking is on with a
  non-zero weight? (Proposed: yes, including the Conversation app's
  speaking pause, when the head holds still.)
- When tracking stops: ease the offset back to 0 so the body returns to the
  angle the app commands? (Proposed: yes, min-jerk, like the app's exit.)
- Automatic body yaw: the app turned it off. Keep it on as a safety net (it
  only acts beyond 65°, which following should prevent) or turn it off while
  following? To be tested.
- A target in the offset model: Zone A's target is an absolute body angle;
  converted to an offset against the app's angle at that moment. While an
  app's own body move is playing, the measured body moves, which already
  invalidates Zone-A evidence; Zone B can still act.
- To verify: that `inverse_kinematics_safe` keeps the given body yaw
  exactly below 65°, so automatic body yaw cannot disturb the controller's
  measurements.
