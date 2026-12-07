---
name: task-contracts
description: >
  How to define what success means for a robot task before writing the program: goal relations,
  the verifier that judges each trial (and that the program cannot influence), unknown as a
  legitimate outcome, budgets, resets, and which trials are for development and which are held
  out. Use this skill whenever a robot task is requested or changes ("pick up the red block",
  "stack these", "sort by colour", "make it wave", "put the tube in the rack"), before writing a
  robot program, when someone asks "did it work?" about a robot run, when a run's success was
  judged by the program itself or by eye, and when designing an evaluation or benchmark for a
  robot. Pair with trial-evaluation for how many trials and how to report them.
---

# Task Contracts

An agent that writes a robot program and then decides whether it succeeded will, often enough,
decide that it did. Self-assessed success is unreliable for people too; for an agent iterating
quickly it is a trap, because every change "works". The fix is old engineering practice: write
the acceptance test before the code, and have something other than the program run it.

A task contract is that acceptance test for a physical task. It takes a few minutes, it is
agreed with the user, and after that it does not change to fit the results.

## What a contract contains

Write it as a small file next to the work (`task.yaml` or similar). Template and worked
examples: `references/contract-template.md`.

1. **Instruction:** the request in the user's words.
2. **Goal relations:** the end state as checkable relations between named things, not as a
   motion. If the harness already defines the goal and scores it, copy its relations once you
   have seen them (print them before moving anything) rather than restating them from the
   instruction. `on(block_red, target_x)`, `in(tube_3, rack_slot_b2)`, `gripper_open`,
   `arm_at(home, tol=0.02 rad)`. Include tolerances ("centre within 15 mm of the X", "upright
   within 10°") and whether the objects must be at rest.
3. **Verifier:** what decides each relation, and with what known error. Options, from most to
   least independent: simulator ground truth; a separate measurement (a tracker, a scale, a
   fixed camera with a scripted check); a vision model judging reference images against the
   result; a person confirming. The program under test is never its own verifier. Details:
   `references/verifiers.md`.
4. **Outcomes:** `success`, `failure` (with which relation failed), and `unknown` (the verifier
   could not tell: occlusion, a frame missed, a person not sure). Unknown is counted and
   reported, never quietly turned into success or dropped.
5. **Budget:** a time or step limit per trial. Running out is a failure, not a retry.
6. **Initial conditions and reset:** what the scene looks like at the start of a trial, how
   much it varies, and who or what resets it. A trial that starts from a wrong scene is not a
   trial; note it and redo it.
7. **Trials:** which initial conditions are for development and which are held out for
   evaluation, decided now. In simulation these are seeds; on hardware they are recorded
   starting layouts (photograph them). See `trial-evaluation` for how many. Note which
   situations the task allows (an occupied target, parts touching, a far start) and whether the
   development trials include each; held-out trials will.
8. **Safety conditions:** what ends a trial immediately (leaving a workspace, a force limit, a
   collision, the operator's stop). A safety stop is recorded as its own outcome.

## Rules once it exists

- **The contract does not change to fit the results.** If it turns out to be wrong (a tolerance
  impossible to measure, a relation that doesn't capture what the user meant), stop, say why,
  agree a new version with the user, and record that the contract changed. Results under
  different contract versions are not comparable.
- **Keep the verifier out of the program's reach.** The program should not read the verifier's
  output, the ground truth, or the held-out trials. In simulation, the evaluator's state stays
  on the developer side; on hardware, the verifier's camera or check runs separately from the
  program's own sensing, even if it uses the same camera.
- **The agent's own account is not a verdict.** After a run, "I believe it placed the block"
  is a claim to check against the verifier, not a result. Record where they disagree: that rate
  of false success is worth knowing.
- **A person can be the verifier.** On hardware that is often the honest choice early on. Ask a
  specific question ("Is the block's whole base inside the square?") rather than "did it work?",
  and record the answer as given.

## Before writing the program

Read the contract back to the user in two or three lines and get agreement: "Success is: the
red block resting on the X with its centre within 15 mm, the gripper open and the arm back at
home, judged from the overhead camera by a scripted check, with you confirming anything the
check marks unknown. Five layouts for development, ten held out. A trial ends after 60 s or on
any safety stop." Then start `step-structured-programs`.

## Common mistakes

| Mistake | Consequence | Instead |
| --- | --- | --- |
| Goal written as a motion ("move to x, close, move to y") | Success means the code ran, not that the task happened | Goal as relations in the world |
| The program reports its own success | False successes look like progress | A separate verifier |
| Unknown counted as success, or dropped | Inflated rates | Count and report unknowns |
| Held-out layouts chosen after seeing results | Overfitting you cannot see | Choose them before the first run |
| Tolerances added after a near miss | The bar moves to meet the code | Version the contract; restart the count |
| "Looks right" from a single camera angle | Misses height, tilt, a block resting on an edge | A verifier that can measure each relation |
