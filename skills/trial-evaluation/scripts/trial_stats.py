#!/usr/bin/env python3
"""Small, dependency-free statistics for robot trials.

    trial_stats.py rate 9 10                 # success rate with a 95% Wilson interval
    trial_stats.py compare 1,1,0,1,1 1,1,1,1,1    # paired comparison (same trials, A vs B)
    trial_stats.py budget 0.9                # trials needed to show a rate above a bar

Outcomes for `compare` are 1 (success) and 0 (failure), one per trial, in the same trial order
for both programs. Unknown outcomes should be resolved or reported separately, not coded as 0/1.
"""

from __future__ import annotations

import math
import sys

Z95 = 1.959963984540054


def wilson(successes: int, trials: int, z: float = Z95) -> tuple[float, float]:
    """Wilson score interval for a binomial proportion."""
    if trials == 0:
        return (0.0, 1.0)
    p = successes / trials
    denom = 1 + z * z / trials
    centre = (p + z * z / (2 * trials)) / denom
    half = z * math.sqrt(p * (1 - p) / trials + z * z / (4 * trials * trials)) / denom
    return (max(0.0, centre - half), min(1.0, centre + half))


def mcnemar_exact(only_a: int, only_b: int) -> float:
    """Two-sided exact McNemar test on the discordant pairs (binomial, p = 0.5)."""
    n = only_a + only_b
    if n == 0:
        return 1.0
    k = min(only_a, only_b)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2**n
    return min(1.0, 2 * tail)


def trials_for_bar(bar: float, z: float = Z95, max_trials: int = 10000) -> int | None:
    """Fewest trials, all successful, whose Wilson lower bound exceeds `bar`.

    This is the best case: any failure raises the number needed.
    """
    for n in range(1, max_trials + 1):
        if wilson(n, n, z)[0] > bar:
            return n
    return None


def _rate(args: list[str]) -> None:
    successes, trials = int(args[0]), int(args[1])
    low, high = wilson(successes, trials)
    print(f"{successes}/{trials} = {successes / trials:.0%}, 95% Wilson interval {low:.0%} to {high:.0%}")


def _compare(args: list[str]) -> None:
    a = [int(x) for x in args[0].split(",")]
    b = [int(x) for x in args[1].split(",")]
    if len(a) != len(b):
        sys.exit("Both programs must be run on the same trials, in the same order.")
    only_a = sum(1 for x, y in zip(a, b) if x and not y)
    only_b = sum(1 for x, y in zip(a, b) if y and not x)
    print(f"A: {sum(a)}/{len(a)}  B: {sum(b)}/{len(b)}  on the same {len(a)} trials")
    print(f"only A succeeded: {only_a}, only B succeeded: {only_b}")
    print(f"exact McNemar p = {mcnemar_exact(only_a, only_b):.3f} (two-sided)")


def _budget(args: list[str]) -> None:
    bar = float(args[0])
    n = trials_for_bar(bar)
    print(f"At least {n} trials, all successful, before the 95% Wilson lower bound exceeds {bar:.0%}.")
    for failures in (1, 2):
        m = next((m for m in range(n, 10000) if wilson(m - failures, m)[0] > bar), None)
        print(f"With {failures} failure(s): {m} trials.")


def main(argv: list[str]) -> int:
    commands = {"rate": (_rate, 2), "compare": (_compare, 2), "budget": (_budget, 1)}
    if not argv or argv[0] not in commands or len(argv) - 1 != commands[argv[0]][1]:
        print(__doc__.strip())
        return 2
    commands[argv[0]][0](argv[1:])
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
