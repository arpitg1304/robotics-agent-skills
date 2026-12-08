# Reading a `rah` policy run

## Files

```text
runs/<run>/report.json                 outcome per episode, goal relations, beliefs, policy_steps, first_failed_step
runs/<run>/episode-<seed>/steps.jsonl  one record per step
runs/<run>/episode-<seed>/keyframes/   NNN-before.png / NNN-after.png from the overhead camera (`rah live`, or `--keyframes`)
runs/<run>/episode-<seed>/policy.log   what the policy printed, including a traceback if it crashed
```

A step record:

```json
{"name": "grasp object_1", "status": "failed", "seconds": 1.9, "inputs": {},
 "result": {"contact_at": null},
 "checks": {"holding": {"ok": false}},
 "begin": {"step": 412, "tcp": [0.046, 0.016, -0.008], "gripper": 0.08, "holding": false},
 "end":   {"step": 452, "tcp": [0.046, 0.016, -0.008], "gripper": 0.0, "holding": false},
 "keyframe_before": {"file": "episode-2/keyframes/011-before.png"},
 "keyframe_after": {"file": "episode-2/keyframes/011-after.png"},
 "error": "StepFailed: grasp object_1: holding did not hold"}
```

Statuses: `ok`, `check_failed` (a soft check was false), `failed` (a requirement was false),
`error` (an exception).

## Failure signatures across a run

```python
import json, collections, pathlib, sys

run = pathlib.Path(sys.argv[1])
signatures = collections.defaultdict(list)
for episode in json.loads((run / "report.json").read_text())["episodes"]:
    steps = [json.loads(l) for l in (run / f"episode-{episode['seed']}" / "steps.jsonl").read_text().splitlines()]
    first = next((s for s in steps if s["status"] != "ok"), None)
    retries = sum("(retry)" in s["name"] for s in steps)
    key = (first["name"].split(" ")[0], tuple(k for k, c in first["checks"].items() if not c["ok"])) if first else ("clean",)
    signatures[key].append((episode["seed"], episode["outcome"], retries))
for key, seeds in sorted(signatures.items(), key=lambda kv: -len(kv[1])):
    print(len(seeds), key, seeds)
```

Fix the largest group first. A seed that succeeded with retries still belongs to its failure
group.

## One step in detail

```python
step = next(s for s in steps if s["name"] == "grasp object_1")
print(step["checks"], step["result"])
print("tool moved", [round(b - a, 4) for a, b in zip(step["begin"]["tcp"], step["end"]["tcp"])])
print("ticks", step["end"]["step"] - step["begin"]["step"])
```

Then the step before it: a grasp that caught nothing usually follows a locate or descend whose
numbers were already off. The report's `beliefs` say whether the position claims matched
ground truth; if they did not, start in perception.

## Watching live

`rah live policy.py ... --step` opens the page paused. Step advances one policy step; Run
continues; selecting a step shows its checks, inputs, results, tool state before and after,
and the keyframes with any points the step drew (`s.show_point`). Use it to watch the one step
you are investigating, on the seed that fails, rather than whole runs.

`rah export runs/<run> --seed N --out <dir>` writes a finished episode as a static replay page.
