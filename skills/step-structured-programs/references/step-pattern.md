# A step recorder, and a worked example

## The recorder

Copy this into the program (for example `steps.py` next to `app.py`). It has no dependencies.
It marks each step on the rig, records inputs, entry and exit state, results and expectation
checks, and appends one JSON line per step to a log the developer reads after the run.

```python
"""Record each step of a robot program: inputs, state on entry and exit, results, checks."""

import json
import time
from contextlib import contextmanager


class Step:
    def __init__(self, name, inputs):
        self.name = name
        self.inputs = inputs
        self.result = {}
        self.checks = {}

    def expect(self, what, ok, **detail):
        """Record whether an expectation held on exit, with the numbers behind it."""
        self.checks[what] = {"ok": bool(ok), **detail}
        return bool(ok)


class StepLog:
    """Use as: with log.step("grasp", part="block_0") as s: ..."""

    def __init__(self, rig, observe, path="steps.jsonl"):
        self.rig = rig
        self.observe = observe  # callable returning a dict of the state worth recording
        self.path = path

    @contextmanager
    def step(self, name, **inputs):
        self.rig.mark(name)
        step = Step(name, inputs)
        record = {"step": name, "inputs": inputs, "entry": self.observe(), "t0": time.monotonic()}
        try:
            yield step
            record["status"] = "ok" if all(c["ok"] for c in step.checks.values()) else "expectation_failed"
        except Exception as error:
            # An episode ending (budget, safety, success) is recorded, then propagates.
            record["status"] = "interrupted" if type(error).__name__ == "EpisodeOver" else "error"
            record["error"] = f"{type(error).__name__}: {error}"
            raise
        finally:
            record["result"], record["checks"] = step.result, step.checks
            record["seconds"] = round(time.monotonic() - record.pop("t0"), 3)
            try:
                record["exit"] = self.observe()
            except Exception as error:  # state may be unreadable once an episode has ended
                record["exit"] = {"unavailable": str(error)}
            with open(self.path, "a", encoding="utf-8") as handle:
                handle.write(json.dumps(record) + "\n")
```

What to put in `observe()`: the few numbers a person would look at first when the step went
wrong. For an arm with a gripper: tool position, gripper opening, the grasp or contact signal.
Keep it cheap; it runs twice per step.

## Worked example on rah

The reference app in `harness/examples/pick_place/` already marks its phases and claims its
beliefs. With the recorder, each phase also leaves a record that says whether it achieved what
it was for. A shortened version of its loop:

```python
import math
from drivers import Arm, Gripper, Tracker
from steps import StepLog


def run(rig):
    arm, gripper, tracker = Arm(rig), Gripper(rig), Tracker(rig)
    layout = rig.task["layout"]
    clearance = layout["clearance_height_m"]
    parts = {p["name"]: p for p in layout["parts"]}
    targets = {t["name"]: t["position"] for t in layout["targets"]}

    def observe():
        gripper_state = rig.read("gripper")
        return {"tcp": [round(v, 4) for v in arm.tcp()],
                "gripper": round(gripper_state["position"], 4),
                "object_detected": gripper_state["object_detected"]}

    log = StepLog(rig, observe)

    for relation in layout["goal"]:
        part, goal = parts[relation["a"]], targets[relation["b"]]
        name = part["name"]

        with log.step(f"locate {name}", tracker_id=part["tracker_id"]) as s:
            x, y, z = tracker.locate(part["tracker_id"])
            s.result["position"] = [round(v, 4) for v in (x, y, z)]

        with log.step(f"approach {name}", target=[x, clearance, z]) as s:
            gripper.open()
            error = arm.move_to([x, clearance, z], seconds=1.5)
            s.expect("tcp_converged", error < 0.004, error_m=round(error, 4))

        with log.step(f"descend {name}", target=[x, y, z]) as s:
            error = arm.move_to([x, y - 0.004, z], seconds=2.0)
            s.expect("tcp_converged", error < 0.004, error_m=round(error, 4))

        with log.step(f"grasp {name}") as s:
            holding = gripper.grasp()
            rig.claim("holding", id=part["tracker_id"] if holding else None)
            s.result["holding"] = holding
            if not s.expect("object_between_jaws", holding):
                gripper.open()
                continue

        # ... lift, carry, lower, release, withdraw: the same shape, each with its expectation.
```

After a run, the first record whose `status` is not `ok` is where diagnosis starts:

```bash
python3 - <<'EOF'
import json
for line in open("steps.jsonl"):
    r = json.loads(line)
    if r["status"] != "ok":
        print(r["step"], r["status"], r["checks"], "entry:", r["entry"], "exit:", r["exit"])
        break
EOF
```

## On other stacks

- **ROS 2:** publish each step record as a message or log line (and record it with
  `ros2 bag record`); mark steps with a `std_msgs/String` topic so they line up with joint states
  in the bag.
- **LeRobot scripts:** write the step log next to the episode, and include the frame index at
  step entry and exit so steps can be found in the recorded video.
- **Behavior trees:** each leaf action is a step; record the same fields when it ticks to
  success or failure.
