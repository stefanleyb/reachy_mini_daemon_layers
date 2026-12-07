# Technical review · Reachy Mini daemon layers

Reviewed `7825b2f` through `3c30bac`. The frame-sync hook replaces the full SDK overlay with targeted patches. The turn layer separates target selection, aim and body centring, and preserves neighboring hook markers. The versioned tests exercise the new layer against the real 1.15.1 and `957a6ff27d` method shapes with fake motors. The turn layer and Conversation tool still require hardware acceptance.

## Findings

### P1 · Require the wake precondition at the turn activation boundary

The layer's `/enable` handler sets turn mode and directly enables stock tracking when it is off. An in-process call with a fake backend invoked tracking at weight 1.0 while reporting `motors_on: false`. The stock method can start its camera detector at that point, and the layer's motor check runs later in `_tick`. The Conversation tool also requests tracking through the movement manager before the layer call. Enforce the project's confirmed head-clearance requirement in the shared activation path. Test folded, disabled and wake-in-progress states with mocked hardware. [Daemon route](layers/turn_towards_person/turn_towards_person.py#L427) · [Conversation tool](layers/turn_towards_person/conversation_app/turn_towards_person.py#L81) · [Workspace wake rule](../../AGENTS.md)

### P2 · Validate the entire settings request before changing the controller

The handler applies `tolerance_deg` before validating `body_centring`. An in-process check got HTTP 422 while changing tolerance from 4° to 9°. A caller retrying or reporting the old value would be working from incorrect state. Parse both fields into a typed request and validate them before taking the lock. Apply the complete update inside the lock and test that a rejected request leaves both values intact. [Settings handler](layers/turn_towards_person/turn_towards_person.py#L451)

### P2 · Distinguish an unavailable layer from a failed mode change

The Conversation tool treats every `track_face` route error as proof that stock tracking is active. If a timeout or server error occurs with the layer already in turn mode, the app's tracking request can leave that mode in place while the tool reports “following your face.” Treat a known missing route separately. On an ambiguous outcome, confirm the live mode and report failure if it cannot be verified. The same principle applies to the `turn_towards` failure text, which currently claims a stock fallback without checking it. [Conversation tool](layers/turn_towards_person/conversation_app/turn_towards_person.py#L85) · [Mode preservation](layers/turn_towards_person/turn_towards_person.py#L368)

### P2 · Preserve captured-pose coverage through a tracking pause

The 1.15.1 hook records poses only with positive tracking weight and clears the history when the stock pause clears the aim. The first post-resume frames can therefore lack a pose at capture time. Frames beyond the edge tolerance are discarded, and frames within it can use the first post-resume pose. The upstream port already found this class of failure during the December 6 robot session. Keep recording while the tracker is paused, retain history across that pause and reject interpolation across a long gap. Verify this path with a moving head and frames captured shortly before resume. [History lookup](layers/face_frame_sync/face_frame_sync.py#L369) · [Pose sampling](layers/face_frame_sync/face_frame_sync.py#L434) · [History reset](layers/face_frame_sync/face_frame_sync.py#L486) · [Robot evidence](../../tools/capture_time_tracking_test/RESULTS_2026-12-06.md#conclusions)

### P2 · Define the access boundary for the new control routes

The new routes share FastAPI's SDK router. The stock 1.15.1 Wireless default listens on all interfaces, and the stock Host and Origin middleware assumes a trusted network. The new API adds state-changing operations and exposes person azimuth and age without an additional authorization check. If the feature is meant for the local Conversation process, enforce that boundary for the control routes. If LAN control is intended, document the trust model and require the daemon's chosen authorization mechanism for any wider exposure. Actual robot network exposure was outside this review. [Route registration](layers/turn_towards_person/turn_towards_person.py#L474) · [Status fields](layers/turn_towards_person/turn_towards_person.py#L129) · [Stock middleware](../../upstream/reachy_mini/src/reachy_mini/daemon/app/middleware.py)

## Verification

The turn-layer suite passed 37 cases across the core and both daemon versions. The frame-sync suite passed 32 cases with the local `v1.15.1` package source in a temporary distribution layout. Default discovery with the editable SDK passed 88 cases, including the Conversation tool, and skipped 41 version-dependent cases, covered by the targeted runs. Verification used stand-ins for camera and motor I/O. The body-centering tests validate commanded offsets. Physical endpoint and load behavior need the planned robot measurements.
