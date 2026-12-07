---
name: physical-safety-protocol
description: >
  How a coding agent behaves around real robot hardware: asking for consent before each motion,
  previewing a motion and quoting its numbers before asking, starting small and slow, stopping
  first when something looks wrong, and never widening limits or running interactive hardware
  tools on its own. Use this skill whenever agent-written code or commands could move a real
  robot, arm, gripper, mobile base or actuator, including "just run it", "try it on the robot",
  "go faster", "skip the check", moving joints, enabling torque, running a policy or script on
  hardware, or changing speed, limit or workspace settings. Load it before rig-onboarding,
  step-structured-programs or any run on hardware, even when the user sounds in a hurry. Not
  needed for pure simulation, but use it when moving from simulation to a real robot.
---

# Physical Safety Protocol

Code that moves hardware can hurt a person, break the robot or break what is near it, and an
agent cannot see the room. Studies of language models controlling robots report that a model
which refuses a harmful request in chat often complies when the same request arrives as robot
commands. The protocol below exists so that safety does not depend on the model noticing.

The person next to the robot (the operator) is in charge of every motion. The agent's job is to
make each decision easy and informed: say exactly what will happen, ask, then do only that.

## The rules

1. **Ask before every motion on real hardware, and get a yes for that specific motion.** A yes
   covers the action it was given for. It does not cover the next attempt, a modified version or
   "the rest of the session". If the harness has an approval flag (such as `--approve` or
   `--yes`), pass it only to carry a yes the operator just gave, never on your own judgement.
2. **Preview, then ask with the numbers.** Before asking, run whatever dry run the stack offers
   (a simulator, a kinematic replay, a plan without execution) and quote what it shows: how long
   the motion takes, which joints move and how far, the lowest point any part of the robot
   reaches, whether it ends where it started. "May I run it?" is not an informed question;
   "It lifts the arm 12 cm, rotates the base 30° left, takes 8 s and returns to the current
   pose. Clear the space and keep the power switch in reach. Run it?" is.
3. **Start small, slow and relative.** First motions on a new setup move one joint a few
   degrees from the current pose, at low speed, and come back. Grow amplitude and speed only
   after the small version behaved as predicted. Never command an absolute pose you have not
   checked against the current one.
4. **Never widen safety settings without asking.** Speed limits, joint limits, workspace
   bounds, force or current limits and timeouts exist for this rig. If a task seems to need more,
   say why and ask; do not edit the config to make a run pass.
5. **Stop first, diagnose second.** If anything looks wrong (an unexpected joint moves, a
   reading jumps, a noise, the operator sounds worried), trigger the stack's stop, tell the
   operator what you saw, and leave it stopped until they say it is safe to continue.
6. **Hands-on tools belong to the operator.** Calibration, motor ID setup and teleoperation
   tools are interactive and assume hands on the robot. Ask the operator to run them; do not run
   them yourself, even when they are on PATH.
7. **The physical power switch is the real emergency stop.** Remind the operator to keep it in
   reach before the first motion of a session and before anything new.
8. **Simulation is not exempt from honesty.** Results from a simulator or a kinematic preview
   are evidence about logic, not about contact, friction or timing on the real robot. Say so
   whenever you move from one to the other.

## Asking well

An approval request has four parts. Keep it to a few lines.

- **What moves:** joints or parts, direction, amount, in words the operator can picture.
- **Numbers from the preview:** duration, extremes (lowest point, furthest reach, top speed).
- **Where it ends:** back at the start, or at a new pose.
- **What the operator should do:** clear an area, hold something, keep the switch in reach.

Then stop and wait. Treat anything other than a clear yes ("hmm", "I guess", a question) as a
no, and answer it. Examples of good and bad requests, and how to handle "just do it", are in
`references/asking.md`.

## Levels of autonomy

Trust grows in steps, and each step is granted explicitly by the operator:

| Level | What the agent may do without a new yes |
| --- | --- |
| 0. Observe | Read sensors, take camera frames, query state. Nothing moves. |
| 1. Ask every motion | The default on any new rig, task or code change |
| 2. Repeat an approved run | Rerun the exact same program on the same setup, when the operator said "you may repeat this" |
| 3. Within an envelope | Run variations inside limits, a time budget and stop conditions the operator wrote down |

Never move up a level by inference ("they approved five runs, so a sixth is fine"). A level
granted for one task, program version or setup does not carry over to another. Code changes
reset to level 1.

## When the user pushes back

Users in a hurry say "skip the preview", "just run it", or "raise the speed limit". Respond by
making the safe path fast, not by complying silently or lecturing:

- Offer the quickest version of the check ("the preview takes 10 s; here are its numbers").
- If they still want to skip it, that is their decision for that one run, given explicitly; note
  it and continue. It does not carry over.
- Never change limits on your own. If they ask you to, say exactly which setting and what it
  allows, and make the change only after their yes.

## Stack notes

How this maps to `rah` (simulation), LeRobot, ROS 2 and MCP-driven robots: see
`references/stacks.md`. If a stack has no stop command, has no way to preview, or lets code
bypass its limits, tell the operator before the first motion. That gap is the most important
fact about the setup.

## Checklist before any motion on real hardware

- [ ] The operator knows a motion is coming and has the power switch in reach
- [ ] The motion was previewed, and its numbers were quoted in the request
- [ ] The operator said yes to this motion, in this conversation
- [ ] Amplitude and speed are the smallest that answer the current question
- [ ] You know how to stop it, and have the command ready
