**What you see today**

With face tracking on, Reachy Mini's head follows you nicely, but its body stays where it was. Walk to one side and the robot ends up with its head twisted far over its shoulder, looking at you sideways. The body only moves once the head is 65° away from it (the automatic body yaw that keeps the head within its mechanical limits). By then the pose already looks strained, a bit "painful", and the robot never really turns to face you.

People don't do that. When someone talks to us from the side, our shoulders soon follow our head, and if they stay there, we turn our whole body to face them. Doing the same would make Reachy Mini feel far more present, and it is also a clear signal: *"I'm fully turned towards you now."*

**Why in the daemon rather than in an app**

We first wrote this as an app, and later realised that was slightly illogical: the daemon has more information, especially now that it keeps the recent history of the robot's positions. Moving it into the daemon made it both simpler and better:
- Face tracking already runs in the daemon, at every control tick. The body has to react to where the head is aiming right now. An app only sees that through the network, a moment late.
- Head and body are solved together. The daemon can turn the body underneath while the head stays on the face, in one computation. An app sending body targets ends up fighting the tracking and the automatic body yaw.
- The daemon's own moves (emotions, wake-up, sleep) and the app's poses can play *around* the person's direction, and finish facing them. An app does not know about the daemon's moves.
- Every app gets it, with the same behaviour, instead of each app rewriting it. The 65° automatic body yaw already lives in the daemon; this extends the same idea.

**What we built and use daily (as a local daemon layer on 1.15.1)**

Two zones, inspired by how a neck feels:
- **The pain border (40°):** as soon as the head is 40° away from the body, the body follows at once and keeps the head within 38° of it: the shoulders follow the head.
- **The discomfort zone (beyond 15°):** if the head stays more than 15° to one side for a while (1.5 s), the body turns calmly, in one smooth 1.5 s movement, to face the person.

These values come from testing on our robot and from what looked right to us; they are probably not the best for everyone, so they are settings.

It relies on three other changes, which we think belong in the same discussion:
- **Safety: a slower return to the front after the face is lost.** With the body following, the robot can face much larger angles, and the stock return to the front became too violent. We cap it at 40°/s.
- **The body motor reaching its target.** With the shipped gains (P=200, I=0), the body often stops 2–8° short of where it is asked to go. An integral gain (I=25 at the motor's register; it is reset at every power cycle, so we write it at start-up) makes the body turn reliably.
- **A stricter body angle limit.** With the integral gain, a target the body cannot physically reach makes the motor push until something gives: that jammed our robot three times. We bound the body to ±120° (our robot reaches about +150° / −143°).

#1479 reports this same motor oscillating slightly with the current gains; any change to its gains should be checked against that too.

**Proposal**

An option of face tracking, for example `start_head_tracking(weight, follow_with_body=True)`, off by default, with the two zones as settings. We have a working implementation and would like to open a PR for it, if this direction suits you.
