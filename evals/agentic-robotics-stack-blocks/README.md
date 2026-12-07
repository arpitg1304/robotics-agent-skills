# Agentic robotics skills: stack three blocks in ARMATURE

A fresh coding agent was given only the [agentic-robotics](../../skills/agentic-robotics/SKILL.md)
skills, the [robot-app-harness](../../skills/robot-app-harness/SKILL.md) skill and the `rah`
harness, and asked to make a simulated Franka Panda stack three blocks. This folder holds what it
produced and what the harness measured, unedited except for removing local file paths from the
reports.

<table>
<tr>
<td width="50%"><img src="../../docs/assets/agentic-robotics/stack-blocks-seed109-success.gif" width="100%" alt="Held-out seed 109: the Panda picks three blocks and stacks them on the target in order; the report shows success."></td>
<td width="50%"><img src="../../docs/assets/agentic-robotics/stack-blocks-seed108-slipped.gif" width="100%" alt="Held-out seed 108: the third block lands on the stack, then slides off when the gripper opens; the report shows slipped."></td>
</tr>
<tr>
<td>Held-out seed 109: success.</td>
<td>Held-out seed 108, the one failure: the top block slides off as the jaws open.</td>
</tr>
</table>

The clips are `rah replay` re-simulations of the scored episodes, recorded frame by frame at 2×
speed; the viewer confirmed each replay matches the recorded run.

## Setup

| | |
| --- | --- |
| Agent | Claude Code subagent, Claude Opus 5.5, starting with no context except the prompt below |
| Skills it read | `agentic-robotics`, `task-contracts`, `step-structured-programs`, `failure-repair`, `trial-evaluation`, `robot-app-harness` |
| Rig and task | `armature-panda-bench`, `stack-blocks` (dev seeds 1-5, held-out seeds 101-110) |
| Rules | Write a contract first; develop on dev seeds only; at most 12 dev runs; then freeze and run `rah verify` once. Reading the reference solution (`harness/examples/`) or the simulator internals was not allowed. |
| Simulator | ARMATURE v0.1.0: velocity-limited kinematic servos, approximate collision |

## What happened

| Run | Program | Result | What it was for |
| --- | --- | --- | --- |
| dev 1 | `c5462d88bd13` | 0/5 (expected) | A discovery app: dump the layout, transform tracker readings to the world frame and claim them. All 15 position claims were within 0.99 mm of the truth, so the sensor integration was confirmed before any task code existed. |
| dev 2 | `aae3e5bcbd31` | 5/5 | The full program, written as named steps (locate, approach, descend, grasp, lift, carry, lower, release, withdraw) with a step recorder |
| held-out | `aae3e5bcbd31` | **9/10** (95% Wilson interval 60% to 98%) | One `rah verify` on the frozen program |

Total: 3 harness runs, about 4 minutes and 95k tokens for the agent.

**The failure was predicted.** The dev run passed 5/5, but the agent's own step records and the
trace showed a near-miss: the top block sagged about 2 mm in the gripper between lift and place,
so the arm lowered slightly too far, pressed the block into the stack and the block jumped
sideways by up to 20 mm when the jaws opened. The agent wrote this down, with a candidate fix,
*before* running the held-out seeds, then froze the program anyway because that was the agreed
stopping rule. Held-out seed 108 failed in exactly that way. It did not tune on the held-out
result; see [NOTES.md](NOTES.md).

## What this does and does not show

- It shows the method working end to end on one task: contract first, sensor integration
  checked by claims before task code, a program whose steps explain its failures, a diagnosis
  made from evidence, and a result reported with its interval and its known defect.
- It is one run of one agent on one task, in simulation, with an early version of the skills
  (they have changed since). On its own it says nothing about whether the skills make agents
  better; that takes repeated runs against agents without them. Nothing here is evidence
  about real hardware.
- 9/10 on ten seeds is consistent with a true success rate anywhere from about 60% to 98%.

## Files

- [contract.yaml](contract.yaml): the task contract the agent wrote before the program.
- [NOTES.md](NOTES.md): its log of each attempt: change, hypothesis, result, whether the
  explanation was confirmed.
- [app/](app/): the frozen program (`app.py`, `drivers.py`, `steps.py`) and `LESSONS.md`.
- [results/](results/): the ledger, the dev and held-out reports, and step records for dev seed 5
  (the near-miss) and held-out seeds 108 and 109.

## Reproduce

From the repository root, with ARMATURE installed (`rah setup armature`):

```bash
harness/bin/rah verify --rig armature-panda-bench --task stack-blocks \
  --app evals/agentic-robotics-stack-blocks/app/app.py
```

The simulator is deterministic per seed, so this gives the same 9/10, with seed 108 `slipped`,
at app digest `aae3e5bcbd31`. To watch an episode: `harness/bin/rah replay runs/<run> --seed 108`.

## The prompt

The agent was told to read the six skills, work in an empty workspace, write a contract before
the program, structure the program as named steps that record state, develop only on dev seeds
with one change per attempt and a note per run, keep `NOTES.md`, stop after dev seeds pass or 12
dev runs, run `rah verify` once, not read `harness/examples/` or `harness/rah/backends/`, not
edit the harness, task, rig or seeds, and report honestly, including failures and which skill
guidance did or did not change what it did.
