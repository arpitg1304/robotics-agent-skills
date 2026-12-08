# Recovery patterns

## One retry, decided by a camera check

```python
from rah import policy as p

PLACED_TOLERANCE_M = 0.015


def transfer(ctx, name, target, attempt):
    """Locate, pick, place and verify `name`. Returns the measured placement error."""
    tag = name if attempt == 1 else f"{name} (retry)"     # retries are visible as their own steps
    ...                                                   # locate, pick, place: each a step
    with p.step(f"verify {tag}") as s:
        park_out_of_view()
        placed = locate(ctx, [name], s)[name]             # a fresh look, arm out of the way
        error = p.horizontal_distance(placed, target)
        s.check("placed on target", error < PLACED_TOLERANCE_M, error_m=round(error, 4))
        return error


def main(ctx):
    for relation in ctx.layout["goal"]:
        name, target = relation["a"], ctx.target(relation["b"])
        for attempt in (1, 2):                            # bounded
            try:
                if transfer(ctx, name, target, attempt) < PLACED_TOLERANCE_M:
                    break
            except p.StepFailed:                          # a requirement failed mid-way
                p.gripper(ctx.devices["gripper"]["open"]) # known state, then start over
```

What makes this safe:

- The retry begins with `locate`, so it acts on where the part is now.
- `verify` is a soft check that returns its measurement; the loop decides.
- `StepFailed` from a requirement (nothing grasped, part lost) is caught at the level that has
  a recovery, and the gripper is put in a known state first.
- `p.EpisodeOver` is not caught anywhere: when the episode ends, the policy ends.

## Where to catch what

| Failure | Catch at | Recovery |
| --- | --- | --- |
| Object not found | The locate step's caller | Move the arm out of view, look again, try the other camera; then stop |
| Grasp caught nothing | The pick routine's caller | Re-locate; change approach height or opening once |
| Part lost in transit | The transfer loop | Open the gripper, re-locate, start the transfer again |
| Placed off target | The transfer loop (from `verify`) | Re-pick and place again |
| Target unreachable | Nowhere | Stop: the plan is wrong, a retry will not fix it |
| Safety stop, episode over | Nowhere | Let it propagate |

## Budgets

Every recovery costs time. Give the task a step or time budget, check what is left before
starting a retry, and prefer finishing the remaining objects over a third attempt at one.

Take the cost of an attempt from the run, not from a guess: record the steps the first
transfer used and compare what is left with that. A guard written as a fixed number refuses
retries that would have fit (a 450-step guess against a measured 330 has thrown away a
recoverable trial), or allows one that cannot finish.

```python
started = p.state()["step"]
error = transfer(ctx, name, target, attempt=1)
cost = p.state()["step"] - started                       # what one attempt costs here
remaining = ctx.task["step_budget"] - p.state()["step"]
if error >= PLACED_TOLERANCE_M and remaining > cost * 1.1:
    transfer(ctx, name, target, attempt=2)
```

A verify step with no recovery behind it only records the failure. If the policy checks a
placement, decide what it does when the check fails, and make sure a development trial reaches
that branch.

## Reporting

Count, per trial, how many steps were retries. In the result report, give "passed cleanly" and
"passed after recovery" separately (`trial-evaluation`). If most passes needed recovery, the
first attempt has a cause to find (`failure-repair`).
