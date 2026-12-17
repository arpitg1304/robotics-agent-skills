"""Offline tests of the verifier's scoring, isolation and sampling rules."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

HARNESS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HARNESS), str(HARNESS.parent / "robot-env-protocol")]

from rah import bench

TASK = "mixed-width-v1"
SPEC = {"id": TASK, "version": 1, "track": "tracker", "robotId": "panda",
        "engine": "cannon", "physicsMode": "kinematic", "contactModel": "legacy",
        "objective": "placement-v1", "budgets": {"ticks": 3600, "readBudget": 8, "timeoutSeconds": 30, "resets": 0},
        "publicSeeds": [42, 43, 44, 45], "scoring": {"toleranceMm": 18, "holdTicks": 15}}
POLICY = "from rah import policy as p\np.finish()\n"
REFERENCE = POLICY + "# Private reference stub\n"
PASS = {"ok": True, "ticks": 801, "reads": 2, "goalErrorM": [0.01, 0.012],
        "outcome": "success", "stableTicks": 15, "checksPassed": [True, True]}
FAIL = dict(PASS, ok=False, outcome="policy-error", checksPassed=[True, False], stableTicks=0,
            failure={"step": "grasp", "tick": 81, "line": 23, "error": "Holding failed"})


def project(seed):
    return {"robotId": "panda", "physicsMode": "kinematic", "seed": seed,
            "entities": [{"id": role + str(i), "role": role} for i in (1, 2) for role in ("part", "zone")],
            "task": {"blocks": [{"id": str(i), "kind": "pickPlace", "object": f"part{i}", "target": f"zone{i}"}
                                for i in (1, 2)],
                     "stages": [{"blockId": str(i), "kind": "release", "object": f"part{i}",
                                 "target": f"zone{i}", "tolerance": 0.018} for i in (1, 2)]}}


class BenchTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        self.policy = self.home / "input.py"
        self.policy.write_text(POLICY)
        self.ref = self.home / "ref.py"
        self.ref.write_text(REFERENCE)
        self.audit = self.home / "sealed"
        for name in ("benchmarks/generate.mjs", "package-lock.json", "dist/armature-experiment.mjs"):
            path = self.home / name
            path.parent.mkdir(exist_ok=True)
            path.write_text("")
        self.spec = self.home / "benchmarks" / (TASK + ".json")
        self.spec.write_text(json.dumps(SPEC))

    def verify(self, count=1):
        return bench.evaluate(TASK, self.policy, armature=self.home, verify=True, episodes=count,
                              reference=self.ref, audit_dir=self.audit)

    def test_invalid_inputs_never_launch(self):
        with patch.object(bench, "_invoke") as invoke:
            for args in ({"mode": "vision"}, {"episodes": 5}, {"episodes": True}, {"verify": True},
                         {"reference": self.ref}, {"episodes": 0}):
                with self.assertRaises(bench.BenchError):
                    bench.evaluate(TASK, self.policy, armature=self.home, **args)
            self.policy.write_text("import os")
            with self.assertRaises(bench.BenchError):
                self.verify()
            self.assertFalse(self.audit.exists())
            with self.assertRaises(bench.BenchError):
                bench.describe("../other", self.home)
            for field in ("contactModel", "engine", "physicsMode", "budgets"):
                self.spec.write_text(json.dumps({**SPEC, field: "different"}))
                with self.assertRaises(bench.BenchError):
                    bench.describe(TASK, self.home)
            invoke.assert_not_called()

    def test_dev_keeps_failed_steps_and_counts_timeouts(self):
        over = dict(FAIL, reads=8, outcome="read-limit")
        timeout = subprocess.TimeoutExpired("worker", 30)
        with patch.object(bench, "_invoke", side_effect=[*map(project, SPEC["publicSeeds"]), PASS, FAIL, over, timeout]):
            score = bench.evaluate(TASK, self.policy, armature=self.home)
        self.assertEqual([r["seed"] for r in score["rows"]], SPEC["publicSeeds"])
        self.assertEqual(score["rows"][1]["failure"], FAIL["failure"])
        self.assertEqual(score["successRate"], 0.25)
        for key in ("passed", "policyErrors", "readLimitFailures", "timeouts"):
            self.assertEqual(score[key], 1)
        self.assertEqual(score["rows"][3]["outcome"], "timeout")

    def test_frozen_submission_private_samples_and_aggregate_only(self):
        requests = []

        def worker(cmd, home, payload=None):
            if payload is None:
                self.policy.write_text("# modified after freezing")
                return project(int(cmd[-1]))
            request = json.loads(payload)
            requests.append((request["source"], request["project"]["seed"]))
            self.assertEqual(request["mode"], "tracker")
            self.assertTrue(request["compact"])
            self.assertEqual(request["readBudget"], 8)
            return FAIL if requests[-1] in ((REFERENCE, 999), (POLICY, 1234)) else PASS

        with patch.object(bench.secrets, "randbits", side_effect=[42, 999, 1234, 1234, 2345]), \
                patch.object(bench, "_invoke", side_effect=worker):
            score = self.verify(2)
        self.assertEqual(requests, [(REFERENCE, 999), (REFERENCE, 1234), (REFERENCE, 2345),
                                    (POLICY, 1234), (POLICY, 2345)])
        self.assertEqual(score["policyHash"], hashlib.sha256(POLICY.encode()).hexdigest())
        self.assertEqual(score["passed"], 1)
        self.assertEqual(score["total"], 2)
        self.assertEqual(score["policyErrors"], 1)
        for key in ("rows", "seed", "referenceHash", "projectHash", "failure", "goalErrorM", "audit"):
            self.assertNotIn(key, score)
        self.assertNotIn("Holding failed", json.dumps(score))
        self.assertEqual(self.audit.stat().st_mode & 0o077, 0)
        self.assertEqual(len(list(self.audit.glob("candidate-*.json"))), 3)
        private = json.loads((self.audit / "private.json").read_text())
        self.assertEqual([r["seed"] for r in private["rows"]], [1234, 2345])
        with self.assertRaises(bench.BenchError):
            self.verify()

    def test_incomplete_screening_never_scores(self):
        with patch.object(bench.secrets, "randbits", side_effect=[51, 52, 53, 54]), \
                patch.object(bench, "_invoke", side_effect=[item for i in range(51, 55) for item in (project(i), FAIL)]):
            with self.assertRaisesRegex(bench.BenchError, "private set"):
                self.verify()
        self.assertFalse((self.audit / "private.json").exists())

    def test_malformed_verdict_fails_closed(self):
        for payload in ({"error": "private crash"}, dict(PASS, checksPassed=[False, True]),
                        dict(PASS, reads=9), dict(PASS, ticks=3601), dict(PASS, stableTicks=14),
                        dict(PASS, goalErrorM=[0, 0.019]), dict(PASS, ok=False), dict(PASS, outcome="failure")):
            with patch.object(bench, "_invoke", return_value=payload):
                with self.assertRaises(bench.BenchError):
                    bench._trial(self.home, project(42), POLICY)

    def test_incompatible_scene_and_runtime_drift(self):
        invalid = project(42)
        invalid["task"]["stages"][1]["tolerance"] = 1
        with patch.object(bench, "_invoke", return_value=invalid):
            with self.assertRaises(bench.BenchError):
                bench.evaluate(TASK, self.policy, episodes=1, armature=self.home)

        def mutate(*_):
            (self.home / "dist/armature-experiment.mjs").write_text("updated")
            return PASS

        with patch.object(bench, "_generate", return_value=project(42)), patch.object(bench, "_trial", side_effect=mutate):
            with self.assertRaisesRegex(bench.BenchError, "changed"):
                bench.evaluate(TASK, self.policy, episodes=1, armature=self.home)
