# Result report template

```markdown
# <Task>: evaluation of <program> v<version>

**Claim:** <one sentence, scoped to what was tested>. Example: "On the desk SO-101, the program
places the red block on the X in 9 of 10 held-out layouts."

## Held-out results
| Outcome | Count |
| --- | --- |
| Success | 9 |
| Failure | 1 (layout H07: slipped during carry) |
| Unknown | 0 |
| Safety stop | 0 |
| Excluded | 0 |

Success 9/10, 95% Wilson interval 60% to 98%.

## Conditions
- Environment: hardware (or: simulation, <simulator>, with its fidelity limits)
- Rig record: <name> v3 (<hash>)
- Program: <hash or commit>; contract: v1
- Verifier: <type>; audited against a person on <n> end states: <false success> false
  successes, <false failure> false failures, <unknown> unknowns
- Trials: held-out layouts H01-H10, chosen before development began

## Comparison (if any)
Same 10 layouts. Previous version 7/10. Discordant pairs: only the new version succeeded on 2,
only the old on 0. Exact McNemar p = 0.50: not significant; the new version is no worse on
these trials.

## How we got here
- Development: <n> versions on dev layouts L01-L05; the changes that were kept, one line each,
  with whether their explanation was confirmed.
- Human effort (hardware): <minutes> on resets, approvals and diagnosis, if measured.

## Not verified
- Behaviour outside the 20 x 15 cm pickup area, under different lighting, or with other blocks.
- <anything else>
```

Keep the claim no stronger than the table under it.
