<!-- Title: feat(tracking): let the body follow the head (follow_with_body) -->

## Issue

Closes #1637

## Description

Today, face tracking turns Reachy Mini's head towards you. The body only moves when the head reaches its limit relative to the body (65°). Then it moves just enough to keep the head within that limit.

With this option, the robot turns to face you, the way a person would. First the shoulders follow the head. Then, if you stay there a moment, the whole body turns calmly towards you. It is a small change in code. It makes a big difference in how present the robot feels.

```python
mini.start_head_tracking(follow_with_body=True)
```

**How it moves.** The body follows the head like a neck that does not like being twisted.
- **The pain border (40°).** The head is 40° away from the body. The body follows at once. It keeps the head within 38° of it.
- **The discomfort zone (beyond 15°).** The head stays more than 15° to the same side for 1.5 s. The body then turns calmly, in one smooth 1.5 s movement, to face where the head looks. It waits while the head is already coming back. A quick glance to one side does not turn the body.

We tuned the zones, delays, speeds and limits together over several test sessions on the robot. The values looked natural to us. They are probably not the best for every robot or every taste. They live in one settings object, `BodyFollowSettings`, in code for now.

**When it steps aside.** The body follows only while face tracking is on and active. It never adds anything to a body command.
- A daemon move starts (an emotion, a goto, wake-up, sleep). The body is handed to the move exactly where it is. Following stays off during the move.
- The client changes its body target. The new target applies exactly as sent. The client decides whether its movement is centred on the person.
- Following resumes calmly once body commands have stopped for 1.5 s. The first action after a resume is a calm turn, so nothing snaps.
- Tracking is paused (weight 0). The body holds where it is.
- Tracking or the option stops. The body eases back to the client's target. With motors off, it is released at once.

The automatic body yaw (65° relative, 160° absolute) stays underneath, unchanged.

**Safety.** With the body following, the head can face much larger angles than before. The return to the front after a face loss became too fast. While the option is on, that return is limited to 40°/s.

**Not in this PR, but worth knowing.** On our robot the body only became precise with two more changes. They are your motor tuning, so we describe them rather than change them.
- With the shipped gains (P=200, I=0), the body often stops 2–8° short of its target. An integral gain (I=25) makes it reach it. We write it at start-up, since it resets at power-off.
- With that gain, a target the body cannot physically reach makes the motor push until something gives. It jammed ours three times. So we bound the body to ±120°. Our robot reaches about +150° / −143°.

#1479 reports this motor oscillating slightly with the current gains. Any gain change should be checked against it too.

**Not compatible with the current Conversation app.** We tried it with the app. It does not work well, and it can feel dangerous. When the conversation begins, the app takes control of the head and body. Its first small body command makes the body step back to the app's angle at once. The head is elsewhere at that moment. The result is a strange, fast twist.

Making it compatible needs deeper refactoring, beyond this PR. The daemon would need to receive relative and absolute commands. A movement can even be absolute vertically and relative horizontally. Relative commands would need strong protection of the physical limits. Today the daemon cannot tell from the live stream of targets what an app means. The head is at +30° and the app asks for +20°: is that a move to 20°, or to 50°? This is not specific to body following. Body following only makes it much more visible.

Off by default: nothing changes for existing apps. `follow_with_body=None` keeps the current choice.

Not changed in this PR: the documentation (SDK page, head-tracking example, REST reference) and the JavaScript SDK.

## Testing

New unit tests in `tests/unit_tests/test_body_follow.py` (18 tests). They cover:
- the two zones, the delay and the calm first action;
- holding, stopping, and motors off;
- the option travelling with the command, and `None` keeping it;
- the offset reaching IK, and the option off changing nothing;
- a move taking the body where it is, and no following during a move;
- a client body command applying as sent, and a constant client target not stopping following;
- a pause holding the body;
- the face-loss return capped at 40°/s.

With Pollen's existing move and tracking tests: 272 passed. ruff and mypy are clean on the changed files.

On a Reachy Mini Wireless, this branch on top of `main` (c0fa275a64). Face tracking with `follow_with_body=True`. A person walked freely around the robot for 3 minutes. The body followed from −67° to +106°. The face was seen 87% of the time. There was no error. The client's body target stayed at 0 throughout. For this check the body motor also had the integral gain described above, as on our robot every day. Our ±120° bound applies before this PR's offset, so it was not active during this check.

In a slightly modified MuJoCo simulation (modified precisely to allow face tracking tests, see #1622), with a life-size portrait moved around the robot. Our harness ([reachy_mini_sim_face_tracking](https://github.com/stefanleyb/reachy_mini_sim_face_tracking)) calls the tracking step and this PR's body step in the simulation loop. It also renders the head camera without the viewer (#1623).
- Portrait at 10°: the body stays still.
- Staying at 35°: one calm turn of the body to 30°.
- A fast walk to 95°: the body follows at once and ends at 92°.
- A goto (head straight, body 0°) while following: no jump, and the goto applies. The body stops at about 29°, held by the 65° automatic body yaw, since tracking keeps the head on the portrait. After 1.5 s of quiet, the body turns back calmly.
- Back to the front, then sleep: the body returns to 0° and the robot folds straight.

A first version of this behaviour runs on our robot as a local daemon layer on 1.15.1. This PR is a compact rewrite of it for `main`. It adds the rules for stepping aside on body commands.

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

I ran it on my robot and chose the behaviour and its values with the agent over several sessions. I have not reviewed the code.

Assisted-by: Claude:claude-opus-5-5
