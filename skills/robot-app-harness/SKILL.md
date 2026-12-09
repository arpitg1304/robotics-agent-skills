---
name: robot-app-harness
description: >
  Closed-loop workflow for writing robot application software against a rig (a robot plus its
  sensors and actuators) using the `rah` harness in this repository: probe the devices, write
  drivers and task code, run it in simulation, read the evaluator report, and iterate until it
  passes held-out seeds. Use this skill when the user asks to make a robot do a task, to
  integrate a sensor or actuator into a robot application, to write pick-and-place or other
  manipulation code for a rig, or to "vibe code" robotics software and verify it in a simulator.
  Trigger on mentions of rah, rig manifests, robot task specs, the ARMATURE simulator, probing
  robot devices, device descriptors, running or verifying a robot app, held-out seeds, or
  diagnosing why a simulated robot task fails.
---

# Robot App Harness Skill

Write robot software the way you write any other software with a test suite: discover what
is there, write code, run it, read what failed, fix it. The harness supplies the parts
robotics normally lacks: a uniform view of the hardware, a resettable world, and an
evaluator you cannot argue with.

## When to Use This Skill

- The user names a robot and a task and wants working code, not advice.
- A sensor or actuator has to be integrated into an application (frames, units, rates, limits).
- A robot application fails in simulation and the cause has to be found.

It does not replace the domain skills. Load `robotics-software-principles` for structure and
`robotics-testing` when the code needs its own tests.

The method behind this loop, on any harness or on real hardware, is in the `code-as-policy`
skills: `physical-safety-protocol`, `task-contracts`, `step-structured-programs`,
`failure-repair` and `trial-evaluation`.

The harness drives scripted applications against a simulated rig today. Learned policies and
real hardware are separate skills: `lerobot` for the SO-101 and its datasets, `imitation-learning`
and `robot-reinforcement-learning` for training policies, `robot-data-quality` for auditing
demonstrations, and `mujoco` or `isaac-sim` for other simulators.

## One program, three ways to run it

A robot program for `rah` is a **policy**: a Python program of named steps that uses
`rah.policy`. The same file runs three ways:

```bash
rah run    policy.py --rig <rig> --task <task>    # dev seeds, fast, no window: iterate on this
rah live   policy.py --rig <rig> --task <task>    # watch it step by step in a browser page
rah verify policy.py --rig <rig> --task <task>    # held-out seeds, once the policy is frozen
```

Rigs come in two kinds, and the policy has to perceive accordingly:

- **Bench rigs** (`armature-panda-bench`, `armature-so101-bench`) have an object tracker:
  `p.read("tracker")`, in the tracker's own mounted frame, below the control rate, with noise.
  Runs need no browser and take about a second per episode.
- **Camera rigs** (`*-cameras`) have RGB-D cameras and no tracker: `p.look("overhead")`. The
  policy works out which object is which and where it is. Runs use a headless browser to render
  the images and take a few seconds per episode.

For how to write a good policy (perception, motion, checks, recovery), load the
`code-as-policy` skill; its `references/rah-policy-api.md` is the API reference. This skill
covers the harness and the loop around it.

(An older format, an app file defining `run(rig)` against the raw device bus, still runs with
`rah run --app app.py`. Write new programs as policies.)

## Setup

`rah` is the `robot-harness` Python package (Python 3.10+, Node.js 22+ for the simulator;
Chrome for camera rigs and `rah live`). If `rah` is not on PATH, install it from the
robotics-agent-skills repository with `pip install ./robot-env-protocol ./harness`, or run `harness/bin/rah` from a
checkout without installing.

```bash
rah doctor               # confirms the simulator backend loads
rah setup armature       # only if doctor cannot find ARMATURE
rah list                 # built-in rigs and tasks
```

Rigs and tasks are given by built-in name (`armature-panda-bench`, `stack-blocks`) or by a
path to a JSON file.

## The Loop

### 1. Probe before writing anything

```bash
rah probe --rig armature-panda-bench
rah show task stack-blocks
```

The probe output is the ground truth about the machine: each device's kind, units, limits,
rate, frame and mounting transform, and the services it offers. Read all of it. Do not assume
a sensor reports in the world frame, at the control rate, or without noise; the descriptor says.

Read the task too: `instruction` is the request, and the task lists its seeds; iterate only on
`dev`. The goal is not always in the task file (only tasks with their own goal list it), but it
is always in the run-time context:

| `ctx.layout[...]` | Contents |
| --- | --- |
| `"goal"` | Goal relations the run is scored on, e.g. `{"rel": "at", "a": "object_0", "b": "target_2"}` |
| `"targets"` | Target names and positions (the object's centre when placed) |
| `"parts"` | Part names, `height_m`, `grip_width_m`, `appearance`, and `tracker_id` on bench rigs |
| `"clearance_height_m"`, `"home_tcp"` | A safe travel height and the home tool position |

`ctx.devices` has the descriptors and `ctx.task` the seed, step budget and control rate. A
first run that moves nothing and records `ctx.layout` in a step costs one dev run and removes
the guessing.

### 2. Write the policy

```bash
rah init my_policy --rig <rig> --task <task>   # creates my_policy/policy.py and LESSONS.md
```

```python
from rah import policy as p

def main(ctx):
    with p.step("locate object_0") as s:          # a named step: marked, recorded, checkable
        ...
        s.check("found", found)                   # records an expectation
    with p.step("grasp object_0") as s:
        r = p.close_until_contact()
        s.require("holding", r["state"]["holding"])   # a failed require ends the step

p.run(main)                                       # runs main, then steps until the episode ends
```

Read everything robot specific from `ctx.devices` and `ctx.layout`. Hard-coding a joint count,
a gripper width, a frame offset or a pose that only one arm can reach makes the policy fail on
the next rig.

#### How an episode ends, and what counts as success

The task succeeds when **every goal relation holds, the gripper is open and the parts are at
rest**. The episode ends the moment that is true: the next primitive raises `p.EpisodeOver`,
and code after that point never runs (so a final "go home" may never execute in a passing
run). The episode also ends on the step budget or a safety violation.

`p.run(main)` handles this: it stops cleanly when the episode ends mid-policy, and after `main`
returns it keeps the simulation stepping until the episode ends. A program that exits without
that has not succeeded, even with every block in place; the report labels it `returned_early`.

Two habits cost nothing and make every later failure cheaper to diagnose:

- A step per decision, each with a check. Reports say which step failed first.
- `p.claim("object_position", id=0, position=[x, y, z])` (world frame) whenever you compute an
  object pose from a sensor, and `p.claim("holding", id=0)` after a grasp. The report scores
  claims against simulator ground truth. A large error with a failing task means the sensor
  integration is wrong (frame, stale sample, units), not the motion.

### 3. Run on dev seeds and read the report

```bash
rah run my_policy/policy.py --rig <rig> --task <task> --note "what this attempt changes"
```

Read the per-episode lines top to bottom:

| Signal | Meaning |
| --- | --- |
| `outcome` | `success`, `never_grasped`, `slipped`, `disturbed`, `not_released`, `off_target`, `fell`, `safety_violation`, `app_error`, `returned_early` (every goal held but the program exited before the episode ended) |
| `progress` | Share of stages reached (grasped, lifted, placed per part). Rising progress with no new successes is still progress |
| `goal not met` | Which goal relations fail at the end |
| relation timeline | When each relation became true or false, and during which step |
| `belief check` | Your claims disagreed with ground truth |

`runs/<run>/report.json` has everything, including `policy_steps` and `first_failed_step` per
episode. `episode-<seed>/steps.jsonl` has each step's inputs, results, checks and tool state;
`episode-<seed>/trace.jsonl` has joint, tool and object positions through the episode. Compute
from these instead of guessing: for a placement error, print the tool-to-object offset at each
step and see where it grows.

To let the user watch, run `rah live my_policy/policy.py ...` (add `--step` to start paused and
advance one step at a time). It opens a browser page and blocks until closed, so start it in
the background. `rah export runs/<run> --out <dir>` writes an episode as a static replay page
(run with `--frames` first if it should animate).

### 4. Change one thing, rerun, compare

Every run appends to `runs/ledger.jsonl` with a digest of the program's source, your note, and
per-seed outcomes. Use it to tell whether a change helped. Runs are deterministic per seed,
so a different result means the code changed it.

- Fix the earliest failing step first.
- Five seeds are few, and runs are cheap. Before keeping or discarding a change on a one-seed
  difference, rerun with more: `--seeds 1 2 3 4 5 6 7 8 9 10`.
- Revert changes that do not help. An unexplained fix is a future regression.

### 5. Verify on held-out seeds

```bash
rah verify my_policy/policy.py --rig <rig> --task <task>
```

This is the acceptance gate. Do not tune against it: if it fails, form a hypothesis, test it
on dev seeds, and verify again. Report the held-out number to the user as measured.

### 6. Record what the rig taught you

Add durable, rig-specific facts to `LESSONS.md` in the workspace (for example "the tracker
updates every other tick; average only fresh samples"). Read it before the next task on that rig.

## Rules

- **The program sees devices, the developer sees the evaluator.** Never copy ground truth from
  a report or trace into the program. One that passes by reading the answer is worthless.
- **Do not edit the harness, task, rig or seeds to make a run pass.** If one looks wrong,
  say so and stop.
- **A safety violation is a bug, not noise.** The tool left the workspace; find out why
  before retrying.
- **Report fidelity honestly.** The ARMATURE backend uses velocity-limited kinematic servos
  with approximate collision. Passing here shows the logic and the integration are sound. It
  is not evidence the code will work on hardware, and the handover must say so.

## Common Failures

| Symptom | Likely cause |
| --- | --- |
| `never_grasped`, large belief error | Sensor reading used in the wrong frame: a tracker's mount transform not applied, or a camera estimate from a view the arm was blocking |
| `never_grasped`, small belief error | Grasp height, or the tool had not converged before closing |
| Placement off by a constant amount | Part sits off-centre in the fingers; measure it in hand and compensate |
| `disturbed` | The open gripper or a carried part hit a part that was already placed; reorder or approach higher |
| `slipped` | Grip force wrong for the part (compare in-hand drift at a few closing targets), lifted before the grip settled, or carried too long |
| Out of step budget | Fixed waits; replace them with convergence checks |
| `EpisodeOver` raised mid-step | Budget, safety, or the task already succeeded; let it propagate (`p.run` handles it) |

## Checklist Before Handing Over

- [ ] `rah verify` result stated with the number of held-out seeds
- [ ] No ground-truth values in the program; belief errors within sensor noise
- [ ] Nothing robot specific hard-coded that a descriptor provides
- [ ] `LESSONS.md` updated
- [ ] Simulator fidelity limits stated
