---
name: policy-monitoring
description: >
  How a code policy watches its own execution and how an agent watches a rollout: a measured
  check at the end of every step, verifying results by looking again with the camera, bounded
  recovery (retry from a fresh measurement, never blind), stopping instead of continuing on a
  false "done", and reading a run step by step from its records and live page. Use this skill
  whenever a robot program should detect and handle its own failures or when reviewing a
  rollout: "did the place succeed", "retry if the grasp fails", "the policy thinks it is done
  but the block fell", silent failures, success detection, runtime verifiers, VLM success
  checks, recovery behaviours, stepping through a run in rah live, or deciding what feedback
  from a run to read.
---

# Policy Monitoring

A robot program that does not check itself fails silently: most placement failures in studies
of agent-written policies finish without raising anything, and a wrong "done" sends the
program on to the next step with the world in the wrong state. Monitoring is the part of the
policy that notices, and the part of the agent's work that reads what was noticed.

There are two loops. Inside a run, the program checks each step and recovers where it has a
real recovery. Between runs, the agent reads the step records and edits the code
(`failure-repair`). Keep them separate: recovery handles variation, repair fixes causes.

## Inside the run

### Every step ends with a measured check

State what the step was for as a predicate on measured state, and evaluate it before moving on:

| Step | Check | Measured from |
| --- | --- | --- |
| Locate | Object found, match score good, size plausible | The view just taken |
| Move | Tool within tolerance of the target; target was reachable | Tool pose, IK residual |
| Grasp | Contact reported; opening at contact matches the part | Gripper state |
| Lift, carry | Still holding | Gripper state after the move |
| Place | Part on the target within tolerance, at rest | A fresh look after the tool has left |
| Whole task | Every goal relation holds | A final look |

Prefer geometric predicates (distance to target, height, enclosed by, in region) on fresh
measurements. The gripper's own signals are cheap and worth reading at every step, but a
proprioceptive "done" alone is wrong often; confirm what matters with the camera.

### Verify by looking again

The decisive check for a placement is a new perception of the part after release, with the arm
out of the camera's view, compared with the target. The program's belief that it placed the
part is not a measurement. The same applies after a failed grasp: look to find out where the
part is now before doing anything else.

### Recovery is bounded and starts from a measurement

A recovery is worth writing when the failure has a cause the retry can change:

- re-perceive, then act again from the new estimate (the part moved, the first estimate was
  poor);
- a different approach side, grasp height or opening after a grasp that caught nothing;
- re-pick a part that was placed off target.

Rules that keep recovery from hiding bugs:

- **Bound it:** one or two attempts per step, and a budget for the task. Running out is a
  recorded failure, not a loop.
- **Never retry blind.** Repeating the same motion from the same stale estimate fails the same
  way and burns the budget.
- **Record every recovery as its own step,** so a run that passed only through retries does
  not look clean. A pass that needed recovery on most trials is a program to repair.
- **Know when to stop.** After a safety event, an unreachable target, or an object that cannot
  be found, stop and report; do not improvise.

A retry structure and where to catch failures: `references/recovery-patterns.md`.

### Do not continue past a false "done"

Use a hard requirement (one that ends the step) where continuing makes no sense: nothing in
the gripper after a grasp, a part lost in transit. Use a soft check (recorded, not raising)
where the task can continue and the record is what matters. Let the harness's end-of-episode
signal propagate; do not catch it.

### Model checks are advisory

A vision-language model asked "is the block on the plate?" is a useful second opinion and a
poor judge: such judges are near chance when success depends on contact. If you call one at
run time, give it a fixed budget of calls, ask one yes/no question about one relation, treat
"cannot tell" as unknown, and never let it overrule a geometric check.

## Between runs: reading a rollout

1. **Start at the first step that is not `ok`,** not at the final outcome. Later failures are
   usually consequences.
2. **Read that step's record:** inputs, result, each check with its numbers, tool state before
   and after, and the keyframes. Then the step before it: was its result already off?
3. **Compare with a passing trial** of the same step: which number differs?
4. **Group failures by signature** (first failing step, which check, how the episode ended).
   Five trials failing at `grasp` with the same check are one problem; fix that before the
   single odd one.
5. **Watch the step, not the whole run.** `rah live policy.py ... --step` starts paused and the page's
   Step button advances one policy step; select a step to see its checks and before/after
   keyframes with the points it drew. Feed yourself numbers and text from the records; a video
   of the whole run carries less.

How to read the files a `rah` run writes, with a script: `references/reading-a-run.md`.

## Checklist

- [ ] Every step has at least one measured check; critical ones are requirements
- [ ] Placements and the final goal are verified by a fresh look
- [ ] Each recovery starts from a new measurement, is bounded, and is recorded as a step
- [ ] Passes that needed recovery are counted and reported
- [ ] Run review starts from the first failing step and its record
