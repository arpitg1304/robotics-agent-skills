---
name: trial-evaluation
description: >
  How to decide whether a robot program works, or whether a change helped, without fooling
  yourself: choose the trial budget before running, keep held-out trials out of development,
  report success rates with Wilson intervals, compare program versions on the same trials with
  a paired test, count unknowns and safety stops, and say what was not verified. Includes a
  dependency-free script for intervals, paired comparisons and trial budgets. Use this skill
  whenever someone asks how reliable a robot program, policy or skill is, whether version B is
  better than A, how many trials to run, or when reporting robot results: "is it better now",
  "it works 9 out of 10", "run the held-out seeds", "benchmark this", "compare the two
  policies", "write up the results".
---

# Trial Evaluation

Robot trials are expensive, so samples are small, and small samples lie. Nine successes out of
ten is consistent with a true success rate anywhere from about 60% to 98%. A change that turns
7/10 into 9/10 has not been shown to help. And a program tuned until it passes the trials it is
tested on has only been shown to pass those trials. This skill keeps the claims inside what the
trials can support.

## Development and held-out trials

Split trials before the first run (`task-contracts` records the split):

- **Development trials:** run as often as you like; their failures drive repair.
- **Held-out trials:** run only to evaluate a version you have stopped changing. Their
  results are reported, not used to choose the next change. If held-out results lead you to
  change the program, those trials have become development trials; pick fresh ones for the next
  evaluation and say so.

On hardware, held-out trials are recorded starting layouts (photographed, or placed from a
generated list), chosen to cover the variation the task allows, and not shown to the program.

**Check that development exercised the whole program.** A small set of development trials can
pass while a branch of the program never runs: a fallback when a target is occupied, a detour,
a retry, a recovery. Held-out trials then meet that branch for the first time. Before freezing,
list the program's branches and, from the step records, which development trials took each
one. A branch no development trial took is untested; say so, and if the task allows that case,
either construct a development trial that reaches it or report it as a known risk with the
result.

**A first all-pass is weak evidence.** Five passes out of five is consistent with a true rate
anywhere from about 57% to 100%: a program that fails three times in ten passes five in a row
one time in six. Before spending the held-out trials:

- **Clear what you already noticed.** An anomaly written down during development (a part that
  lands a centimetre off, a step that passed only after a retry, a signal that reads oddly on
  some trials) is the most likely cause of the held-out failures. Explain it or fix it first.
- **Freeze a program, not an experiment.** If the passing run still varied a setting by trial,
  or carried instrumentation that changes behaviour, remove it and pass again with the uniform
  version.
- **When trials are cheap, run more development trials.** In simulation, twenty development
  trials cost little more than five and separate "works" from "usually works".

If the brief fixes a stopping rule that forbids this ("verify at the first full pass"), follow
the brief, and state in the report which of these three was left open.

## Choose the budget first

Decide how many trials before running, and what result would count as success, so the stopping
point does not depend on the results. Rules of thumb, from the Wilson interval:

| Claim | Trials needed, if every trial succeeds |
| --- | --- |
| "Works more often than not" (lower bound above 50%) | 4 |
| "Works at least 90% of the time" (lower bound above 90%) | 35 |
| Same, allowing one failure | 53 |

Compute others with the script:

```bash
python3 scripts/trial_stats.py budget 0.8
```

If the budget the user can afford cannot support the claim they want, say so before running,
and agree on a smaller claim ("works on these 10 layouts") rather than stretching the result
afterwards.

## Report a rate with its interval

```bash
python3 scripts/trial_stats.py rate 9 10
# 9/10 = 90%, 95% Wilson interval 60% to 98%
```

Report the count, the interval and the conditions together: "9/10 held-out layouts (95%
interval 60% to 98%), SO-101 on the desk rig, program version 4c1d, verified by the overhead
check." Never shorten "19/20" to "95% reliable"; it is a milestone, not a measured rate.

## Compare two versions on the same trials

Run both versions on the same trials, matched one to one (same seeds or same recorded
layouts), and test the discordant pairs, which is what McNemar's test does:

```bash
python3 scripts/trial_stats.py compare 1,1,0,1,0,1,1,0,1,1 1,1,1,1,0,1,1,1,1,1
```

Only the trials where the two versions disagree carry information. If B fixes two trials A
failed and breaks none, that is suggestive but not significant (p = 0.5). Six to zero is
(p = 0.03). Unpaired comparisons across different trial sets are much weaker; avoid them.

When a comparison is inconclusive, say so, and either run more matched trials or keep the
simpler version.

## Count everything

- **Unknown** outcomes (the verifier could not decide) are reported as their own number. Resolve
  them with a person if there are few; never fold them into success or drop them.
- **Safety stops** are reported as their own outcome, with what triggered them.
- **Excluded trials** (a reset went wrong, the operator interrupted) are listed with the reason.
  Decide exclusion rules before running, not after seeing which trials failed.
- **All attempts,** including versions that were abandoned. A result reached after twenty
  versions is different from one reached on the first, and readers should know which it was.

## What a result report contains

1. The claim, scoped to what was tested.
2. Held-out results: successes, failures, unknowns, safety stops, with the Wilson interval.
3. The conditions: rig and its record version, program version, contract version, verifier and
   its measured error rate, simulation or hardware (and the simulator's fidelity limits).
4. The comparison, if any: matched trials and the paired test.
5. What was not verified, and known limitations.
6. The effort: number of development iterations, and for hardware, the human time spent on
   resets, approvals and diagnosis, if measured.

A template is in `references/report-template.md`.

## Mistakes this prevents

| Mistake | What to do instead |
| --- | --- |
| Stopping as soon as the numbers look good | Fix the budget before running |
| Tuning on the held-out trials | Develop on dev trials; evaluate once per frozen version |
| Freezing at the first all-pass with a known anomaly still open | Explain or fix the anomaly, or report it as left open |
| "B is better: 9/10 vs 7/10" | Paired test on the same trials; say it is inconclusive if it is |
| Reporting a rate without an interval | Count plus Wilson interval plus conditions |
| Simulation results presented as hardware results | Name the environment and its fidelity limits |
| Dropping awkward trials | Pre-declared exclusion rules, every exclusion listed |
