---
name: failure-repair
description: >
  How to diagnose and repair a failing robot program from evidence instead of guesses: find the
  earliest step that went wrong, express geometry in the object's and target's frames, separate
  perception bugs from motion bugs using belief checks, change one thing per attempt, revert
  what does not help, fix collisions with collision-aware plans rather than clearance constants
  and retries, and treat your own account of the last change as unverified. Use this skill
  whenever a robot run, trial or episode fails, partly succeeds, or behaves differently than
  expected: "why did the grasp fail", "it keeps dropping the block", "placement is off", "it
  worked yesterday", "fix the robot program", a failed rah run, a safety stop, a flaky result, or
  a report full of failed relations. Use it on simulation and hardware alike.
---

# Failure Repair

Agents rarely lack information about a failure; the trace has it. What goes wrong is turning
that information into the right change. The usual pattern is a plausible patch to the last
thing that happened (raise the approach, add a retry, widen a tolerance) when the cause was an
earlier estimate. The patch passes on some trials, nobody can explain why, and it fails again
later. This skill is about finding the cause first.

## The procedure

### 1. Read before you change anything

Collect what the run recorded: the outcome per trial, the step records (see
`step-structured-programs`), the trace of joint, tool and object positions, belief checks, and
any safety events. If the program did not record steps, add that first; repairing blind wastes
more time than instrumenting.

### 2. Find the earliest step that went wrong

Walk the step records in order and stop at the first one whose expectation failed, or whose
exit state is already off even though it claimed success. The visible failure ("the block
missed the X") is often several steps after the cause ("the block's position estimate was 9 mm
off at locate"). Fix the earliest wrong step; later ones often recover by themselves.

Anomalies from earlier runs count. A part released a few millimetres above its support, a small
steady drift in the jaws, a step that took twice as long as planned: if one was noted and set
aside, check it before inventing a new cause.

### 3. Put the geometry in the right frame

Errors in world coordinates hide their cause. Express them relative to what matters:

- the gripper relative to the object, in the object's frame (is the offset along its long axis,
  across it, vertical?);
- the object relative to the target, in the target's frame;
- the object's yaw relative to the jaws.

"The block landed 12 mm along its own long axis from the target, and it was already 11 mm off
centre in the fingers after grasp" points straight at the cause. "x error 0.008, z error 0.009"
does not. Code for these transforms and a report layout: `references/report-anatomy.md`.

### 4. Classify the failure

| Evidence | Class | Look at |
| --- | --- | --- |
| Belief check large: claimed position or state disagrees with the truth | Perception or integration | Sensor frame and mounting transform, stale samples, units, the wrong object id |
| Beliefs right, tool did not reach the commanded pose | Motion | Convergence and timing, IK solutions, limits, speed |
| Beliefs right, tool reached the pose, object did not follow | Contact and grasp | Grip force (how far the jaws close past first contact), grasp height, jaw opening, settle time before lifting, part off-centre in the jaws |
| A held part drifts in the jaws, or arrives above or below where it was measured | Contact and grasp | Grip force first, then hold time and distance moved; measure the drift's rate before changing motion |
| Something already placed moved | Collision, *or* grasp | Approach path, order of operations, the open gripper's footprint. If the *held* part arrived high or drifting and pushed it, it is a grasp problem: classify it as one |
| Trial ended on a safety stop | Safety | Why the motion went there; never treat it as noise |
| Outcome differs across identical trials | Nondeterminism or the setup | Reset quality, timing races, sensor noise, the rig changed (see `rig-onboarding`) |

Details of common symptoms and their causes: `references/symptoms.md`.

### 5. Form one hypothesis and test it cheaply

State the hypothesis in a sentence ("the tracker reading is used without the mount transform's
rotation"), then find the cheapest test that could prove it wrong: a printed transform, one
trial with an extra measurement, a unit check. Only then change the program.

When something accumulates (drift, creep, error), find what it is proportional to before
choosing a fix: per control tick, per second, per millimetre moved, per contact. "0.4 mm per
tick" and "0.1 mm per mm moved" suggest different fixes (wait less vs move less vs grip
differently), and only the right unit lets you compare settings.

### 6. Change one thing, and record it

One change per attempt, with a note of what it changes and why ("apply the tracker mount
rotation before averaging"). Run the same development trials. Compare against the previous
attempt's results on the same trials, step by step, not only the final success count.

Before each run, write the note in this form, and if "Changes" has more than one line, split
the run:

```text
Run N
Hypothesis: <one sentence>
Changes:    <one change; a speed, timing or tolerance change counts as a change>
Prediction: <the measurement that will move, and in which direction>
Result:     <the measurement, after the run>  -> kept / reverted / explanation unconfirmed
```

- **It helped, and you can say why:** keep it.
- **It helped, but you cannot say why:** be suspicious. An unexplained fix is a future
  regression. Test the explanation.
- **It did not help:** revert it. Do not stack changes that each did nothing; they hide the next
  bug.
- **A continuous setting that hurt at one value is not ruled out.** Grip force, speed, height
  and timing have a response curve. If one value made things worse, try a smaller step or the
  other side of the current value, and record the measured response (drift per mm, error per
  step) at each, rather than a pass/fail.

### 7. Treat your own account as unverified

After an edit, the agent's description of what it changed and why it works is a hypothesis.
Verify it against the next run's step records before building on it. When summarising earlier
attempts, say which explanations were confirmed by measurement and which were not.

## Collisions deserve a real fix

When a carried or open gripper disturbs something, the tempting fixes are a bigger clearance
constant or a retry. Both make the program slower and still fail on the next layout. Fix the
plan instead: the order of operations (place far objects first), approach direction, a carry
height computed from what is actually on the table, or the gripper's opening width. Make the
clearance a function of measured geometry, not a magic number.

## What not to do

- Do not edit the task, the contract, the verifier, the harness or the trial set to make a run
  pass. If one of them is wrong, say so and stop (see `task-contracts`).
- Do not read ground truth or held-out results into the program.
- Do not add retries to hide a failure you have not explained.
- Do not tune on the held-out trials (see `trial-evaluation`).
- On hardware, every repaired version is a new program: preview it and ask before running it
  (see `physical-safety-protocol`).

## Checklist for each attempt

- [ ] The earliest failing step identified from the records
- [ ] Geometry expressed in object and target frames
- [ ] Failure classified; one hypothesis stated, and tested cheaply
- [ ] One change, with a note; same development trials rerun
- [ ] Kept with an explanation, or reverted
