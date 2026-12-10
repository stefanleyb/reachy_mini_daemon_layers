# Face-Loss Return Layer Plan

- Catalog version: `2026-12-09.1`, on the robot (daemon 1.16.0) since 2026-12-09.
- Preserve the narrow loss-only angular-rate cap and stock destination,
  translation, ordinary tracking and reacquisition behavior.
- Replace it only through a separately specified and tested complete loss
  policy. Catalog presence does not establish current robot activation.

## 2026-12-09.1: also slow the hand-back of daemon 1.16.0 (owner decision 2026-12-09)

Daemon 1.16.0 adds a step after the face-loss return: once the aim is back at
the front, `step_head_tracking` fades `_tracking_weight` by `(1 - alpha)` each
tick (alpha = follow speed, 0.25 with face-tracking-tuning) and calls
`clear_tracking_aim()` below 1e-3. The head then moves from the front to the
app's own pose (`target_head_pose`) in about 0.5 s, uncapped. Owner: cap it too.

- [x] Design: the head's target is `interpolate(app pose, aim, weight)`, so a
  weight change of `dw` turns the head by about `dw * D`, D = rotation distance
  between the aim and the app pose. After the stock step, when the weight went
  down while the face is lost, raise it back to at most
  `previous weight - 40 deg/s * elapsed / D` (elapsed capped at 0.1 s, as the
  return). Stock still runs the fade and the final clear; the clear only
  happens once the stock product is below 1e-3, i.e. a last jump of under
  0.13 % of D. Orientation only, like the return (translation stays stock).
  On 1.15.1 the weight never goes down in the step: the new part stays inert,
  so one version suits both daemons.
- Not touched: reacquisition (a new face resets the weight: stock), an app
  pausing tracking (weight 0 requested: stock returns early), tracking off.
- Observability: `face_loss_hand_back_active` on the backend, next to
  `face_loss_return_active`.
- [x] Tests against the real 1.15.1 and 1.16.0 `step_head_tracking`
  (`tests/test_face_loss_return_stock.py`): face lost -> return capped ->
  hand-back capped -> aim cleared; app pose at the front and 60 deg away;
  reacquisition during the hand-back; paused tracking. App 60 deg away, head
  30 deg to the other side: max 40.0 deg/s with the layer (90 deg in ~2.5 s),
  ~750 deg/s for stock 1.16.0 without it.
- [x] Simulator (2026-12-09, `tools/sim_face_tracking`, `LAYER_STACK=1`): on
  1.16.0 the head goes from +29 to the app's -40 deg at ~34 deg/s on average,
  without the stock pause at the front (return and hand-back run on). On
  1.15.1: returns to the front and stays (no hand-back), as before.
- [x] Robot (2026-12-09, 2 min, owner present): hand-back seen four times, head held at the
  app side; measured head speed with no face up to 46 deg/s over 1 s (commanded cap 40).
  Evidence: `runs/2026-12-09-daemon-1.16.0-robot-check/`.
