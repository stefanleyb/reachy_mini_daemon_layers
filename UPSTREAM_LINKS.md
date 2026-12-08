# Layers and what we reported to Pollen Robotics

Each layer that works around a problem in Pollen's software should point to where we reported it,
so we know when it can be switched off. The same list, in a form tools can read, is
`upstream_links.json`. Update both when a layer or a report is added, merged or closed.

| Layer | Reported at Pollen | Switch the layer off when |
|---|---|---|
| face-frame-sync | PR [#1396](https://github.com/pollen-robotics/reachy_mini/pull/1396) (our fix), merged into main on 2026-12-07 | the first released daemon that contains #1396 is installed |
| camera-model | Issue [#1627](https://github.com/pollen-robotics/reachy_mini/issues/1627) (with our measured values) | a released daemon fixes the 1280x720 camera model; re-run the lens check first |
| body-motor-igain | not reported | — |
| face-loss-return | not reported | — |
| body-yaw-calibration | not reported | — |
| turn-towards-person | a behaviour, not a fix | — |
| movement-diagnostics | temporary diagnostic | — |

Reported, but with no layer on the robot:

- Issue [#1624](https://github.com/pollen-robotics/reachy_mini/issues/1624): faces matched by picture position after a pause. Fixed in main by the reset on pause in #1396 (issue left open, owner 2026-12-08). PR [#1629](https://github.com/pollen-robotics/reachy_mini/pull/1629) is now a draft (2026-12-08): room-direction matching while tracking only, keeps the reset; prepares multi-person following.
- PRs [#1622](https://github.com/pollen-robotics/reachy_mini/pull/1622) and [#1623](https://github.com/pollen-robotics/reachy_mini/pull/1623): simulator fixes, on the Mac only.

Pollen work we build on: PR [#1619](https://github.com/pollen-robotics/reachy_mini/pull/1619) (rate-independent face tracking).

- 2026-12-08: Pollen merged [#1610](https://github.com/pollen-robotics/reachy_mini/pull/1610) (corrected camera settings; our #1627 measurements) and [#1611](https://github.com/pollen-robotics/reachy_mini/pull/1611) (drops #1399's 15° trim, aims at the lower face). At their release: retire `camera-model`; drop turn-towards-person's `pitch_trim_deg` (the constant no longer exists in main).
