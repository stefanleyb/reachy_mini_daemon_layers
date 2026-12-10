# Face tracking tuning — Plan

**Status (2026-12-08): 2026-12-08.1 enabled on the robot and owner-approved (2026-12-08).** Branch `feat/face-tracking-body-catch-up`.

## What it is

The face-tracking settings chosen by the owner on the robot on 2026-12-08, taken
out of the shelved `turn-towards-person` layer, unchanged:

| Setting | Default | Range | Pollen | Why |
|---|---|---|---|---|
| `pitch_trim_deg` (how far below the face the head aims) | 9° | 0-20° | 15° (#1399) | with the measured lens (camera-model) 15° looked at the mouth; owner chose 9° |
| `follow_speed` (per-tick easing towards the face) | 0.25 | 0.05-0.5 | 0.15 | with the measured lens the head no longer over-turns and felt less lively; owner chose 0.25 |

Both are live through `GET/POST /api/layers/face-tracking-tuning/{status,settings}`;
a rejected request changes nothing. Nothing else: no head mode, no body.

The other face-tracking fixes stay separate layers (owner, 2026-12-08), because
each retires alone when Pollen releases its fix: `face-frame-sync` (#1396),
`camera-model` (#1610), `face-loss-return`.

## Pollen release

#1611 removes the 15° trim (`_TRACKING_PITCH_TRIM_RAD`) and aims at the lower
face: `pitch_trim_deg` retires then; `follow_speed` maps to `_tracking_p`.
Expect heavy refactoring here at the release.

## Steps

1. [x] Built from `turn-towards-person` 2026-12-08.6 (same code); order 35.
2. [x] Catalog entry; layer manager installs it and verifies the live `/status` version.
3. [x] Offline tests on 1.15.1 and #1619 (`tests/test_face_tracking_tuning.py`, 4 each, incl. running with body-catch-up).
4. [x] Robot: enabled, "track my face" looks exactly as today (9°, 0.25). Done 2026-12-08: owner "very good"; 3 min recorded, 0 errors.
