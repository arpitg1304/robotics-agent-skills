---
name: code-as-policy
description: >
  Entry point for writing robot behaviour as an executable program (a code policy): a program of
  named steps that perceives with cameras, moves with motion primitives, checks its own results
  and is repaired from recorded evidence. Use this skill whenever an agent is asked to make a
  robot, arm or simulated rig do a task by writing code: "make the robot pick up the block",
  "write a policy for stacking", "code as policy", "program the arm from the camera", "run it in
  ARMATURE", `rah live`, or any pick-and-place, sorting, stacking or manipulation task solved
  with a program rather than a trained model. It routes each stage to its skill:
  policy-perception, policy-motion, step-structured-programs, policy-monitoring, failure-repair,
  trial-evaluation, task-contracts, and for real hardware physical-safety-protocol and
  rig-onboarding.
---

# Code as Policy

In this paradigm the model is the engineer, not the controller. It writes a program that turns
camera images into object positions, object positions into motions, and checks after each step
whether the world now looks the way the step intended. The program runs at control rate without
the model; the model comes back between runs, reads what each step recorded, and edits the code.

What decides whether this works is mostly the program's structure and the evidence it leaves
behind. Published results on agents writing robot programs agree on the shape: policies written
as named steps with recorded state are repaired far more reliably than free-form scripts;
perception fails first; held objects get carried through obstacles unless the plan accounts for
them; and "it looks done" is wrong often enough that every success needs a measured check.

## The loop, and the skill for each stage

```text
perceive ──> plan motion ──> program of steps ──> run online, watched ──> repair ──┐
                                   ^                                              │
                                   └──────────────── one change ──────────────────┘
                                                          └──> evaluate on held-out trials
```

| Stage | Load | For |
| --- | --- | --- |
| Before code | `task-contracts` | What success is, who judges it, which trials are held out |
| Perceive | `policy-perception` | Segments, depth and calibration into object positions with a known error |
| Move | `policy-motion` | Pose-target primitives, grasp as a measured setting, carrying a held object safely |
| Structure | `step-structured-programs` | Named steps with inputs, results and checks; drivers read from descriptors |
| Watch | `policy-monitoring` | Per-step checks, re-perception, bounded recovery, reading a run step by step |
| Repair | `failure-repair` | First failing step, object-frame geometry, one change per run |
| Evaluate | `trial-evaluation` | Trial budgets, intervals, paired comparisons, honest reports |
| Real hardware | `physical-safety-protocol`, `rig-onboarding` | Consent before motion; knowing what is actually connected |

Load each skill when you reach its stage, not all at once.

## Running a policy with `rah`

This repository's harness runs a policy as its own process against the ARMATURE simulator.
The same file runs fast in batches for iterating, and watched step by step in a live page: the
3D scene on one side, and on the other every step with its status, inputs, results, checks,
tool state before and after, and overhead keyframes with the points the step chose to draw.

```bash
rah list                                                   # camera rigs end in -cameras
rah run    my_policy.py --rig armature-panda-cameras --task transfer-blocks   # dev seeds, seconds
rah live   my_policy.py --rig armature-panda-cameras --task transfer-blocks   # watch it
rah live   my_policy.py ... --step                         # start paused; advance step by step
rah verify my_policy.py --rig armature-panda-cameras --task transfer-blocks   # held-out, once
```

Iterate with `rah run`: it is fast enough to rerun after every change, and to use more seeds
when a result is in doubt.

A policy is a Python program using `rah.policy`:

```python
from rah import policy as p

def main(ctx):                                   # ctx.layout: goal, targets, parts (+ appearance)
    with p.step("locate block") as s:            # a named step: marked, recorded, shown live
        view = p.look("overhead")                # RGB, depth, unlabelled segments, calibration
        ...
        s.check("block found", found, hue_diff=diff)
    with p.step("grasp block") as s:
        r = p.close_until_contact()
        s.require("holding", r["state"]["holding"])   # a failed require ends the step

p.run(main)                                      # runs main, then keeps stepping to the end
```

The full API, the files a run writes and how to read them: `references/rah-policy-api.md`. A
complete camera-based pick and place: `harness/examples/camera_pick_place/policy.py`. A
stacking policy an agent wrote, with a survey for a clear view, a measured grip and retries:
`harness/examples/camera_stack/policy.py`.

On camera rigs there is no object tracker. The camera gives pixels grouped into anonymous
segments; nothing tells the program which segment is which object or where it is. That is
deliberate: perception is part of the policy. Bench rigs have a tracker instead
(`p.read("tracker")`, in its own mounted frame), for working on motion without perception; a
tracker example is in `harness/examples/tracker_pick_place/policy.py`.

## Habits that hold at every stage

- **The world is the authority.** Measure positions, offsets and openings; do not assume them.
- **A step states what it expects and checks it.** No step ends on "probably".
- **Success is a measured predicate,** checked by looking again, not by the program's intent.
- **One change per run,** with a note, and a record that ties results to the code.
- **Held-out trials stay held out** until the program is frozen.
- **On real hardware a person approves each motion** (`physical-safety-protocol`).

## Other stacks

The skills name concepts, not this harness's functions. On ROS 2 the same policy calls MoveIt
or a controller action for motion and a detector plus depth back-projection for perception; on
LeRobot hardware the primitives wrap the robot's bus and cameras. Each skill's `references/`
says how its part maps.
