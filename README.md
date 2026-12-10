# Reachy Mini Daemon Layers

Small, reversible fixes for your Reachy Mini's own software — each one packaged
so you can switch it on, check it worked, and take it back off.

This is the collection. The machinery that installs and verifies them lives in
the companion repository,
[reachy_mini_layer_manager](https://github.com/stefanleyb/reachy_mini_layer_manager).
You need both.

## What's in here

| Layer | What it fixes, in plain terms |
|---|---|
| **body-motor-igain** | The body motor stops short of where it was told to go. This makes it finish the move. On the robot it was built for, it cut the error from 3.5–5.5° to about 1°. |
| **body-yaw-calibration** | The body's turns are slightly off, and moves start with a visible jolt. This corrects the angle and makes moves start and end smoothly. |
| **face-loss-return** | When the robot loses sight of a face, the head can snap back fast enough to be startling. This caps how quickly it returns. |
| **movement-diagnostics** | Temporary, read-only. Exposes what the robot is *actually* being told to do internally, so you can measure problems instead of guessing. Not a correction — turn it off when you're done. |
| **turn-towards-person** | A behaviour, not a fix. While the robot pays attention to someone, its body calmly centres on that person, and apps can ask the head to *turn towards* the person instead of tracking their face, while their own expressions keep playing. Built 2026-12-05, not yet tried on the robot. |
| **camera-model** | The face tracker misjudges where a face is when it is away from the centre of the picture, so the head aims past the person. This uses the camera settings measured on this robot instead. Reported upstream as [issue #1627](https://github.com/pollen-robotics/reachy_mini/issues/1627). The values are this robot's own: measure yours before using it. |
| **aim-frames** | In development, not in the catalog yet. The robot remembers where the person's face is, and apps can play their head movements around that direction ("centred") or turned towards the person with the head level ("towards") instead of around the robot's front. |
| **head-envelope** | A safety layer. Some head positions are out of the robot's reach, for example in 34 of Pollen's 87 emotions. On today's daemon the head then freezes. This plays the closest reachable position instead. Every head movement goes through it, whatever sends it. |
| **face-frame-sync** | The face tracker uses each camera frame with the head position from the *wrong* moment, causing overshoot. Proposed upstream as [PR #1396](https://github.com/pollen-robotics/reachy_mini/pull/1396) — if that merges, this layer becomes unnecessary. |

⚠️ **Check the values against your own robot.** Motors vary between units, so a
figure that suits one Reachy Mini may not suit another — `body-motor-igain` in
particular carries a specific gain value. Read what a layer does and what value
it sets before you enable it, and adjust it to your robot if needed.

## Getting started

**1.** Clone both repositories side by side:

```
some-folder/
├── reachy_mini_layer_manager/     ← the tooling
└── reachy_mini_daemon_layers/     ← this repository
```

**2.** From the *manager* repository, install onto the robot. Nothing is switched
on yet:

```bash
cd ../reachy_mini_layer_manager
./manage.sh deploy
```

**3.** Disable the robot's motors, then enable the layer you want:

```bash
./manage.sh enable face-loss-return
```

**4.** Check it took effect, and switch it off again whenever you like:

```bash
./manage.sh verify
./manage.sh disable face-loss-return
```

If enabling fails its check, the previous state is restored for you.

## How head-envelope protects the head

### What "out of reach" means

The robot's head sits on six motors.
A position is out of reach when Pollen's own calculation finds no answer.
It is also out of reach when a motor would have to pass its stop.
The stops are Pollen's own, read from the robot's settings file.

### What the layer does

- Every head position goes through it, just before the motors.
- A reachable position passes unchanged.
  The check costs less than a microsecond.
- An out-of-reach position is replaced by the closest reachable one.
- To get there, it gives things up in a fixed order:
  1. the height and the shifts;
  2. then the tilt, in the same direction;
  3. then the turn, towards the body.

### Fast and approximate, on purpose

An out-of-reach position was never meant to exist.
It lies outside the space where movements take place.
So there is no perfect answer to look for.
The layer looks for a good answer, fast:

- it starts from the previous frame's answer;
- it stops at 1/256 of the distance;
- after a time limit, it plays the best reachable position found so far.

The time limit is 1 ms by default.
Change it with `POST /api/layers/head-envelope/settings {"time_limit_ms": 2}`.
The result is always reachable: every candidate the layer keeps has passed the check.

### On the robot

Tested on a Reachy Mini Wireless with daemon 1.16.0, on 2026-12-10.

- All 106 of Pollen's moves were played: 19 dances and 87 emotions.
- No freezes, and no position left out of reach.
- 35 moves needed corrections, exactly the ones predicted offline.
- A correction takes 0.5 ms on average on the robot.
- The status page shows its counts: `GET /api/layers/head-envelope/status`.

## How a layer is put together

Each folder under `layers/` holds the layer's code plus a `verify.py` that
proves it is genuinely in force — not merely installed. `layers.json` is the
catalog: for every layer it records the version, install path, ordering,
which daemon versions it suits, and a SHA-256 for each file, so a modified or
partially copied file is detected rather than silently used.

Most layers hook the daemon through a single `apply()` entry point called at
start-up. `face-frame-sync` is the exception: it is a package overlay of patched
daemon source, which is why its folder holds documentation rather than code.

## Compatibility

Built against **daemon/SDK 1.10.0** on a Reachy Mini Wireless; the layers in
use today are tested against 1.15.1 and 1.16.0 (offline, in the simulator, and on
the robot). Each layer names the daemon versions it suits, and the verifier refuses to report
success on a mismatch. After a daemon update, re-verify before trusting a layer.

## Running the tests

No robot required:

```bash
python tests/test_catalog.py          # the catalog itself: hashes, ordering, verifiers
python tests/test_body_motor_igain.py
python tests/test_body_yaw_calibration.py
python tests/test_face_loss_return.py
python tests/test_face_loss_return_stock.py   # the real stock tracking step, each daemon version
python tests/test_camera_model.py             # runs once per daemon version
python tests/test_face_frame_sync.py          # runs once per daemon version
python tests/test_head_envelope.py            # 1.16.0 and Pollen's main
python tests/test_aim_frames.py               # aim-frames, in development: 1.16.0 and Pollen's main
python tests/test_turn_towards_person.py   # runs on daemon 1.15.1 and Pollen's #1619
python tests/test_turn_towards_person_tool.py   # the Conversation app tool (needs the app clone)
```

## Status and licence

Working tooling from a personal project, not an officially supported product.
Not affiliated with Pollen Robotics.

---

# Technical reference

The material below assumes familiarity with the daemon internals.

## Local commands

Run the sibling manager from the development computer. It reads this catalog by
default; set `REACHY_LAYER_CATALOG_DIR` when the repositories are not siblings.

```bash
../reachy_mini_layer_manager/manage.sh deploy
../reachy_mini_layer_manager/manage.sh list
../reachy_mini_layer_manager/manage.sh verify
../reachy_mini_layer_manager/manage.sh enable movement-diagnostics
../reachy_mini_layer_manager/manage.sh disable movement-diagnostics
../reachy_mini_layer_manager/manage.sh enable face-frame-sync
../reachy_mini_layer_manager/manage.sh disable face-frame-sync
../reachy_mini_layer_manager/manage.sh enable face-loss-return
../reachy_mini_layer_manager/manage.sh disable face-loss-return
../reachy_mini_layer_manager/manage.sh enable body-motor-igain
../reachy_mini_layer_manager/manage.sh disable body-motor-igain
```

`deploy` copies the manager, bootstrap and existing diagnostic files to the
robot. It does **not** change the active daemon configuration and does not
restart the daemon.

The first `enable` or `disable` adopts the effective configuration it finds:
known old paths become the corresponding named layers and unknown paths are
preserved as the base `PYTHONPATH`. It then writes the single authoritative
`zzzz-reachy-local-layers.conf`. Older drop-ins remain recoverable on disk, but
the manager's later-sorting file owns the effective value from then on. Do not
use the older per-layer scripts for activation after adoption.

## Safety and restart behavior

`list` and `verify` are read-only. `enable` and `disable`:

1. require the daemon to report exactly one `motor_control_mode`, equal to
   `disabled`;
2. save the previous manager state and drop-in;
3. restart the daemon (not the robot);
4. wait for its API and verify the exact effective layer order and every active
   layer;
5. restore the previous files and restart again if anything fails.

This transaction detects a hook that fails during an intentional change. On a
later unattended daemon restart, however, the shared `sitecustomize` bootstrap
currently logs a hook exception and lets the daemon continue. An enabled
safety-motivated layer can therefore fall back to stock behavior without a
fail-closed daemon state. That limitation is unresolved and must not be
confused with the manager's transactional enable-time verification.

There is no physical power cycle. Python patches cannot be safely hot-unloaded
from the running process, so one daemon restart while the motors are disabled
is intentional. Enable diagnostics once for a batch of tests, then disable them
once afterward.

## Daemon updates

`list` reports the underlying installed `reachy-mini` package version, and each
layer declares the daemon versions against which it has been checked. A daemon
update does not silently make an old overlay compatible: `enable` and `verify`
will refuse an unsupported pairing.

The maintenance sequence is therefore: inspect the inventory, disable affected
layers while motors are disabled, update the daemon, rebuild/review the layer
against that version, enable it, and let the manager restart and verify it.

## On-robot files

- `/usr/local/bin/reachy-layers` — command entry point
- `/etc/reachy-mini-layer-manager/layers.json` — layer definitions
- `/etc/reachy-mini-layer-manager/state.json` — adopted enabled/base state
- `/opt/reachy-mini-layers/bootstrap/` — the single hook loader
- `/opt/reachy-mini-layers/movement-diagnostics/` — diagnostic code, installed
  but inert when disabled
- `/opt/reachy-mini-layers/body-yaw-calibration/` — body-yaw correction,
  installed but inert when disabled
- `/opt/reachy-mini-layers/face-loss-return/` — permanent loss-return limiter,
  installed but inert when disabled
- `/opt/reachy-mini-layers/body-motor-igain/` — body-motor I-gain write and
  body-yaw clamp, installed but inert when disabled
- `/tmp/reachy_body_motor_igain.json` — the status record the hook writes at
  apply time, read by the verifier when live telemetry is unavailable
- `.../zzzz-reachy-local-layers.conf` — the only manager-owned daemon drop-in

Deploying manager files does not enable the body-yaw correction. Activation is
a separate `enable body-yaw-calibration` operation while motors are disabled.
