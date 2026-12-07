"""Record each step of a robot program: inputs, state on entry and exit, results, checks.
Copied from skills/step-structured-programs/references/step-pattern.md."""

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
