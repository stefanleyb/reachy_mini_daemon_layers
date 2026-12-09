<!-- Title: feat(tracking): let the body follow the head (follow_with_body) -->

## Issue

Closes #1637

## Description

Today, when face tracking follows you around the room, Reachy Mini's head turns and the body only moves once the head reaches its angular limit relative to the body (65°), just enough to keep it there. With this option, the robot turns to face you, the way a person would: first the shoulders follow the head, then, once you have stayed there a moment, the whole body turns calmly towards you. It is a small change in code, and a big one in how present the robot feels.

```python
mini.start_head_tracking(follow_with_body=True)
```

**How it moves.** The body follows the head like a neck that does not like being twisted:
- **The pain border (40°).** As soon as the head is 40° away from the body, the body follows at once and keeps the head within 38° of it.
- **The discomfort zone (beyond 15°).** When the head stays more than 15° to the same side for 1.5 s, the body turns calmly, in one smooth 1.5 s movement, to face where the head is looking. It waits while the head is already coming back, so a quick glance to one side does not turn the body.

These values are not guesses: we tuned the zones, delays, speeds and limits together over several test sessions on the robot, until the movement looked natural to us. They are probably not the best for every robot or every taste, so they live in one settings object (`BodyFollowSettings`), in code for now.

**Where it lives.** In the daemon, next to face tracking, because that is where the information is: the tracking aim at every control tick, the head and body solved together, and the daemon's own moves. The body offset is added to whatever body yaw the client or a move asks for, just before IK; the head keeps looking at the face while the body turns underneath. `goto_target` moves start from the client's frame, so an emotion played while the robot faces you plays around your direction, and "body back to 0" ends facing you. When tracking stops, the body eases back to the client's yaw; with motors off it is released at once.

**Safety.** With the body following, the head can face much larger angles than before, and the return to the front after the face is lost became too fast. While the option is on, that return is limited to 40°/s.

**Not in this PR, but worth knowing.** On our robot the body only became precise with two more changes, which are your motor tuning, so we describe them rather than change them:
- with the shipped gains (P=200, I=0), the body often stops 2–8° short of its target; an integral gain (I=25, written at start-up since it resets at power-off) makes it reach it;
- with that gain, a target the body cannot physically reach makes the motor push until something gives (it jammed ours three times), so we bound the body to ±120° (our robot reaches about +150° / −143°).

#1479 reports this motor oscillating slightly with the current gains, so any gain change should be checked against it too.

Off by default: nothing changes for existing apps. `follow_with_body=None` keeps the current choice.

Not changed in this PR: the documentation (SDK page, head-tracking example, REST reference) and the JavaScript SDK.

## Testing

New unit tests (`tests/unit_tests/test_body_follow.py`, 11 tests): the discomfort turn waits for the delay and ends facing the head; small turns leave the body still; the pain border makes the body follow at once; a quick visit to one side and back does not turn the body; the delay is a setting; stopping eases back, motors off releases at once; the option travels with the command (None keeps it); the offset reaches IK; the option off keeps the client's body yaw; the face-loss return is capped at 40°/s; `goto_target` starts from the client's frame. Together with the existing face-tracking tests: 61 passed. ruff and mypy clean on the changed files.

On a Reachy Mini Wireless, this branch on top of `main` (c0fa275a64), face tracking with `follow_with_body=True`, a person walking freely around the robot for 3 minutes: the body followed from −87° to +135°, the face was seen 97% of the time, no error; the client's body target stayed at 0 throughout (the follow offset is internal). For this check the body motor also had the integral gain described above, as on our robot every day. Our ±120° bound applies before this PR's offset, so it did not apply during this check.

The same behaviour has run on our robot as a local daemon layer on 1.15.1; this PR is a compact rewrite of it for `main`.

In a slightly modified MuJoCo simulation, with a life-size portrait moved around the robot: the simulation loop does not run face tracking at all today (#1622 proposes that), so our harness ([reachy_mini_sim_face_tracking](https://github.com/stefanleyb/reachy_mini_sim_face_tracking)) calls the tracking step and this PR's body step there, and renders the head camera without the viewer (#1623). Portrait at 10°: the body stays still. Staying at 35°: one calm turn of the body to 30°. A fast walk to 95°: the body follows at once and ends at 92°. Back to the front, then sleep: the body returns to 0° and the robot folds straight.

## Tested on

- [x] Reachy Mini Wireless
- [ ] Reachy Mini Lite
- [x] MuJoCo simulation (`--sim`), slightly modified (see Testing)
- [ ] Mockup simulation (`--mockup-sim`)
- [ ] Not applicable (e.g. docs, typo)

## AI assistance

- [ ] No AI involvement
- [ ] AI helped with wording or boilerplate
- [ ] AI wrote code here, and I ran and reviewed it
- [x] An agent produced this PR, and I have not run it myself

I ran it on my robot and chose the behaviour and its values with the agent over several sessions; I have not reviewed the code.

Assisted-by: Claude:claude-opus-5-5
