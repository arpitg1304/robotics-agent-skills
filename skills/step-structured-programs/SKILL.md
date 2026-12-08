---
name: step-structured-programs
description: >
  How to write a robot program so that every failure says where and why it happened: named
  semantic steps (locate, approach, grasp, lift, carry, place, release, verify) that record
  their inputs, state on entry and exit, results and expectations; sensor beliefs stated as
  claims; convergence checks instead of fixed waits; and drivers that read everything robot
  specific from device descriptors. Use this skill whenever an agent writes or restructures code
  that will run on a robot or rig, in simulation or on hardware: pick-and-place, manipulation
  sequences, gestures, scripted skills, a run(rig) app, a ROS 2 node that sequences motions, or a
  LeRobot control script. Also use it when a robot program fails and nobody can tell which part
  went wrong.
---

# Step-Structured Programs

A robot program that fails usually fails silently: the trial ends, the block is in the wrong
place, and the log says nothing about which decision went wrong. Feedback about the final
outcome alone is weak; feedback about each meaningful decision is what lets an agent repair the
program. A controlled study of coding agents writing manipulation policies found repair worked
far better with feedback per semantic skill than per episode (Chen et al., "A Controlled Study
of Models, Skills, Feedback, and Curriculum in Agentic Robotics", arXiv:2611.09030).

So structure the program around the decisions it makes, and have each decision record what it
saw, what it did and whether it got what it expected.

## The structure

```text
drivers (one per device)  ─ everything robot specific comes from the device's descriptor
steps (one per decision)  ─ locate, approach, grasp, lift, carry, place, release, verify
task (sequence of steps)  ─ the order, the loop over objects, what to do when a step fails
```

### Drivers

One class per device: arm, gripper, camera or tracker. Read joint names and counts, units,
limits, rates, frames and mounting transforms from the device's descriptor or the rig record,
not from constants in the code. A hard-coded joint count, gripper width or camera offset makes
the program fail on the next rig, and hides the assumption where nobody will check it.

### Steps

A step is one decision with a purpose you could name to a person: "locate the red block",
"grasp it", "place it on the X". Each step:

- **marks itself** so the trace and the report show which step was running (`rig.mark(...)`,
  a log line, a ROS topic, whatever the stack records);
- **records its inputs** (the target pose, the object id) and **the state on entry and exit**
  (tool pose, gripper opening, contact or grasp signal, the object's estimated pose);
- **states its expectations** and checks them on exit: after `grasp`, an object is detected
  between the jaws; after `place`, the object's estimate is within tolerance of the target;
- **returns its results** explicitly (the estimated pose, whether it holds the object) rather
  than leaving them in shared variables.

Use the step facility the stack provides before writing your own:

- **`rah live`** has steps built in. `with p.step("grasp block") as s:` marks the step, records
  tool state and camera keyframes before and after, and shows it in the live page;
  `s.check(...)` records an expectation, `s.require(...)` also ends the step when it fails,
  `s.result[...]` keeps what the step found, and `s.show_point(...)` draws on the keyframes.
  See the `code-as-policy` skill for the API.
- **`rah run`** records a trace with marks and claims: mark each step, claim beliefs, and add
  the recorder from `references/step-pattern.md` only for expectations the trace lacks.
- **Elsewhere,** that reference has a small recorder to copy.

Choose between a check and a requirement deliberately: a requirement where continuing makes no
sense (nothing in the gripper), a check where the task can go on and the record is what
matters (`policy-monitoring`).

### Claims

Whenever the program derives a belief from sensors ("the block is at x, y, z", "I am holding
it"), state it as a claim the harness can check against ground truth or a verifier
(`rig.claim(...)` in `rah`, or a logged record elsewhere). When a run fails, comparing claims
with the truth separates perception bugs (wrong frame, stale sample, units) from motion bugs.
Claims cost one line and save hours.

## Rules that prevent most bugs

- **Treat grip as a measured setting, not "closed".** A position-controlled gripper told to
  close fully keeps pushing past the part. Find where the jaws first touch it, close a measured
  amount past that, and check how the part sits in the jaws after lifting. On hardware, prefer a
  force or current limit.
- **Wait for convergence, not for time.** Replace `sleep(2)` or `step(100)` with "until the tool
  is within 4 mm of the target, or a timeout". Fixed waits are too long on fast runs and too
  short on slow ones, and they burn the budget.
- **Check sample freshness.** Slow sensors return held samples. Compare timestamps; average
  only fresh readings.
- **Use the sensor's frame.** Transform readings with the mounting transform from the
  descriptor. A sensor almost never reports in the world frame.
- **Move relative to measured state.** Plan from where the arm actually is, read at the start of
  the step, not from where the last step intended it to be.
- **Make failure a value, not a crash.** If a grasp catches nothing, the step returns that, and
  the task decides (retry once from a new approach, skip, or stop). Let the harness's own
  episode-ending exceptions propagate.
- **One concern per step.** If a step's name needs "and", split it. "approach and grasp" fails
  in two different ways that you will want to tell apart.

## Granularity

Steps should match decisions a person would discuss, not every motor command. For pick and
place: locate, approach, descend, grasp, lift, carry, lower, release, withdraw. For a gesture:
move to the start pose, the gesture, return. Too coarse ("do the task") gives no diagnosis; too
fine (one step per waypoint) drowns the report.

## When it runs

Run the program against the task contract (`task-contracts`) on development trials. When a
trial fails, `failure-repair` starts from the step records: the first step whose expectation
failed is where the investigation begins.

## Checklist

- [ ] Drivers read everything robot specific from descriptors
- [ ] Each step is one named decision, marked in the trace
- [ ] Each step records inputs, entry and exit state, results and expectation checks
- [ ] Beliefs from sensors are claimed
- [ ] No fixed waits where a convergence check is possible
- [ ] A failed step returns a value the task handles; episode-ending exceptions propagate
