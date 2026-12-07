---
name: agentic-robotics
description: >
  Entry point for a coding agent doing physical trial-and-error on a robot: picks the right
  method skill for the phase of the work. Use this skill whenever an agent is about to work with
  a real or simulated robot, arm, rig or robot harness, rather than only write ROS or robotics
  code: meeting a new robot, moving hardware, defining what success means for a robot task,
  writing a robot program to run on a rig, diagnosing why a robot run failed, deciding whether a
  change helped, or reporting a robot result. Trigger on "make the robot do X", "get to know my
  arm", "run this on the robot", "why did the grasp fail", "is it better now", "how reliable is
  it", and on any session where the agent's code will move hardware. Routes to
  physical-safety-protocol, rig-onboarding, task-contracts, step-structured-programs,
  failure-repair and trial-evaluation.
---

# Agentic Robotics

A coding agent working on a robot is doing experiments in the physical world. Robotics
knowledge (ROS, perception, kinematics) is rarely what goes wrong. What goes wrong is the method:
moving before asking, writing code before deciding what success means, patching a failure
without finding its cause, and calling a handful of lucky trials a result. These skills teach
the method. They work with any harness: a simulator API, ROS 2, LeRobot scripts, an MCP server,
or a purpose-built robot harness.

Two kinds of "skill" appear in this work. An **agent skill** is a file like this one, which
an agent loads. A **robot skill** is a verified robot program together with the evidence that it
works. The method below is how an agent turns a request into a robot skill.

## Which skill, when

Load each skill when you reach its phase, not all at once: they are written to be read at the
moment they apply, and reading them all up front costs context on every turn.

| Phase | Load | Because |
| --- | --- | --- |
| Anything will move real hardware | `physical-safety-protocol` | Consent, small first motions, stopping first. Load it before any other skill on a real robot. |
| A robot or rig is new to the session | `rig-onboarding` | Find out what is really connected, look through the cameras, make one approved motion, write it down |
| A task has been requested | `task-contracts` | Decide what success is, who judges it and on which trials, before writing code |
| Writing the robot program | `step-structured-programs` | Named steps that record their own state make every failure diagnosable |
| A run failed or behaved oddly | `failure-repair` | Find the earliest step that went wrong, in the object's frame, and change one thing |
| Deciding whether it works, or whether a change helped | `trial-evaluation` | Trial budgets, held-out trials, intervals, paired comparisons, honest reports |

The phases form a loop. On a new robot: onboarding, then a contract, then the program, then
failure and repair until development trials pass, then evaluation on trials the program was not
tuned against. Safety applies the whole time.

```text
onboard ──> contract ──> write program ──> run (dev trials) ──> repair ──┐
                                 ^                                        │
                                 └──────────── one change ────────────────┘
                                                    └──> evaluate (held-out trials) ──> report
```

## Habits that hold in every phase

- **The world is the authority.** Read what the hardware and sensors report; never assume a
  frame, a unit, a rate or a role. When the evidence is missing, say "unknown" rather than guess.
- **Ask before anything moves.** A person near a real robot decides each motion. A yes covers the
  action it was given for and nothing after it.
- **Success is decided before the run, by something other than the program.** An agent grading
  its own trial is not evidence.
- **Change one thing at a time,** and keep a record that ties each result to the code and the
  rig it ran on.
- **Report what was measured,** with the number of trials and what was not verified.

## Harnesses and stacks

The skills name concepts (approval, rehearsal, verifier, envelope, development and held-out
trials), not commands. Map them to the stack at hand:

- **This repository's `rah` harness** (simulation): see the `robot-app-harness` skill. It already
  has a device bus, an evaluator the app cannot see, dev and held-out seeds and a ledger.
- **LeRobot**: see the `lerobot` skill for hardware setup, recording and policies.
- **ROS 2**: see the `ros2` skill; `robotics-testing` for test structure.
- **Any other harness or MCP server**: find its equivalents of read, write, stop, record and
  replay before starting. If it has no way to stop motion, that is the first thing to raise.

Each method skill has a `references/` folder with stack-specific notes where they matter.

## Related skills

`robotics-software-principles` for code structure, `robotics-testing` for tests the program
should carry, `robot-data-quality` and `imitation-learning` when a scripted program should give
way to a learned policy, and `mujoco` or `isaac-sim` for simulators.
