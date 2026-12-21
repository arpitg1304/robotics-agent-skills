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

from rah import bench, experiment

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


class BenchmarkFixture(unittest.TestCase):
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


class BenchTests(BenchmarkFixture):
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


class ExperimentTests(BenchmarkFixture):
    def setUp(self):
        super().setUp()
        self.root = self.home / "experiment"
        experiment.initialize(self.root, TASK, 2, self.home)

    def evaluate(self, first, second, **changes):
        scenes = [{**project(42), **changes}, project(43)]
        with patch.object(bench, "_invoke", side_effect=[*scenes, first, second]):
            return experiment.run(self.root, self.policy, "trial", self.home)

    def test_paired_verification_uses_incumbent_and_one_private_sample(self):
        from rah import verification
        self.evaluate(FAIL, FAIL)
        self.policy.write_text(POLICY + "# improved\n")
        self.evaluate(PASS, FAIL)
        self.policy.write_text(POLICY + "# regression\n")
        self.evaluate(FAIL, PASS)
        self.assertIsNone(verification.report(self.root)["heldOut"])
        scenes = [project(i) for i in range(701, 705)]
        # Public seed 44 is excluded even when development used only 42 and 43.
        screen = [item for scene in scenes for item in (scene, PASS)]
        with patch.object(bench.secrets, "randbits", side_effect=[44, 701, 702, 703, 704]), \
                patch.object(bench, "_invoke", side_effect=[
                    *screen, FAIL, PASS, PASS, FAIL, PASS, PASS, FAIL, FAIL]) as invoke:
            result = verification.verify(self.root, self.ref, self.audit, 4, self.home)
        self.assertEqual(result["selected"], 2)
        self.assertEqual(result["dev"]["gained"], 1)
        held = result["heldOut"]
        self.assertEqual([held[k] for k in ("gained", "lost", "bothFailed", "bothPassed")], [1]*4)
        self.assertEqual(held["selected"]["failures"], {"policy-error": 2})
        self.assertEqual(held["delta"], 0)
        self.assertEqual(result["generalizationGap"], 0)
        requests = [json.loads(c.args[2]) for c in invoke.call_args_list[8:]]
        for i, scene in enumerate(scenes):
            a, b = requests[2*i:2*i+2]
            self.assertEqual(a["project"], scene)
            self.assertEqual(b["project"], scene)
            self.assertEqual(a["source"], POLICY)
            self.assertEqual(b["source"], POLICY + "# improved\n")
        self.assertIn("Holding failed", (self.audit / "pair-1.json").read_text())
        for token in ("Holding failed", "seed", "projectHash", "Private reference stub", "rows"):
            self.assertNotIn(token, json.dumps(result))
        self.assertEqual(verification.report(self.root), result)
        from rah import watch
        dashboard = watch._status(self.root)["comparison"]
        self.assertEqual(dashboard, {key: result[key] for key in ("dev", "heldOut", "selected")})
        with self.assertRaises(ValueError):
            watch._clip(self.root, 2, 701)
        self.assertIn("| Held out | 2/4 | 2/4 | 1 | 1 | +0.0 pp |", verification.markdown(result))
        with self.assertRaisesRegex(ValueError, "Already verified"):
            verification.verify(self.root, self.ref, self.home / "again", 4, self.home)
        path = self.root / "verification-v0003.json"
        saved = json.loads(path.read_bytes())
        saved["report"]["heldOut"]["gained"] = 4
        path.write_text(json.dumps(saved))
        with self.assertRaisesRegex(ValueError, "changed"):
            verification.report(self.root)
        self.assertIsNone(watch._status(self.root)["comparison"])
        self.evaluate(PASS, PASS)
        self.assertIsNone(verification.report(self.root)["heldOut"])

    def test_paired_verification_rejects_unsafe_or_incomplete_runs(self):
        from rah import verification
        self.evaluate(FAIL, FAIL)
        self.policy.write_text(POLICY + "# improved\n")
        self.evaluate(PASS, PASS)
        with patch.object(bench, "_invoke") as invoke:
            for ref, audit, n in [(self.policy, self.audit, 1), (self.ref, self.root / "private", 2),
                                  (self.ref, self.audit, 0), (self.ref, self.audit, 33)]:
                with self.assertRaises(ValueError):
                    verification.verify(self.root, ref, audit, n, self.home)
            invoke.assert_not_called()
        with patch.object(bench, "_screen", return_value=[project(901)]), \
                patch.object(bench, "_invoke", side_effect=[PASS, {}]):
            with self.assertRaises(bench.BenchError):
                verification.verify(self.root, self.ref, self.audit, 1, self.home)
        self.assertIsNone(verification.report(self.root)["heldOut"])

    def test_paired_runtime_drift_does_not_publish(self):
        from rah import verification
        self.evaluate(FAIL, FAIL)
        self.policy.write_text(POLICY + "# improved\n")
        self.evaluate(PASS, PASS)
        runtime = bench._provenance(self.home)
        with patch.object(bench, "_screen", return_value=[project(901)]), \
                patch.object(bench, "_invoke", side_effect=[FAIL, PASS]), \
                patch.object(bench, "_provenance", side_effect=[runtime, {}]):
            with self.assertRaisesRegex(ValueError, "Runtime changed"):
                verification.verify(self.root, self.ref, self.audit, 1, self.home)
        self.assertIsNone(verification.report(self.root)["heldOut"])

    def test_history_tracks_gains_and_losses_at_equal_score(self):
        one = self.evaluate(PASS, FAIL)
        self.policy.write_text(POLICY + "# edit\n")
        two = self.evaluate(FAIL, PASS)
        self.assertEqual(one["passed"], two["passed"])
        self.assertEqual((two["gained"], two["lost"]), ([43], [42]))
        self.assertNotEqual(one["policyHash"], two["policyHash"])
        self.assertEqual((self.root / "v0001/policy.py").read_text(), POLICY)
        score = json.loads((self.root / "v0001/score.json").read_text())
        self.assertEqual(score["rows"][1]["failure"], FAIL["failure"])
        self.policy.unlink()
        self.spec.unlink()
        self.assertEqual(experiment.history(self.root)["revisions"], [one, two])

    def test_rejects_changed_scenes_and_runtime(self):
        self.evaluate(FAIL, FAIL)
        with self.assertRaises(ValueError):
            self.evaluate(PASS, PASS, name="different workcell")
        (self.home / "package-lock.json").write_text("changed")
        with self.assertRaisesRegex(ValueError, "runtime changed"):
            self.evaluate(PASS, PASS)
        self.assertFalse((self.root / "v0002").exists())

    def test_interrupted_run_and_invalid_policy_leave_no_revision(self):
        with patch.object(bench, "_invoke", side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                experiment.run(self.root, self.policy, armature=self.home)
        self.policy.write_text("import os")
        with self.assertRaises(bench.BenchError):
            experiment.run(self.root, self.policy, armature=self.home)
        self.assertEqual(list(self.root.iterdir()), [self.root / "experiment.json"])

    def test_rejects_accidental_edits_and_reinitialization(self):
        self.evaluate(PASS, FAIL)
        with self.assertRaises(FileExistsError):
            experiment.initialize(self.root, TASK, 1, self.home)
        for name in ("experiment.json", "v0001/policy.py", "v0001/score.json"):
            with self.subTest(name=name):
                path = self.root / name
                original = path.read_bytes()
                path.write_bytes(original + b"# edit" if name.endswith(".py") else
                                 json.dumps({**json.loads(original), "extra": True}).encode())
                with self.assertRaises(ValueError):
                    experiment.history(self.root)
                path.write_bytes(original)

    def test_diagnosis_groups_failures_and_compares_arbitrary_revisions(self):
        from rah.diagnostics import diagnose

        with self.assertRaisesRegex(ValueError, "Run a policy"):
            diagnose(self.root)
        failure = dict(FAIL["failure"], line=2)
        self.evaluate(dict(FAIL, failure=failure), dict(FAIL, failure=dict(failure, tick=119)))
        self.evaluate(PASS, FAIL)
        self.evaluate(PASS, PASS)
        first = diagnose(self.root, version=1)
        self.assertIsNone(first["comparison"])
        group, = first["groups"]
        self.assertEqual(group["source"], "p.finish()")
        self.assertEqual(group["count"], 2)
        self.assertEqual([r["failureTick"] for r in group["trials"]], [81, 119])
        self.assertEqual(diagnose(self.root, 2)["comparison"]["sameFailure"], [43])
        self.assertEqual(diagnose(self.root)["comparison"]["gained"], [43])
        latest = diagnose(self.root, against=1)
        self.assertEqual(latest["groups"], [])
        self.assertEqual(latest["comparison"]["gained"], [42, 43])
        for version, against in [(0, None), (4, None), (1, 1), (3, 0)]:
            with self.assertRaises(ValueError):
                diagnose(self.root, version, against)

    def test_diagnosis_distinguishes_changed_failure_regression_and_missing_evidence(self):
        from rah.diagnostics import diagnose

        self.evaluate(PASS, FAIL)
        timeout = {"outcome": "timeout", "ok": False, "reads": None, "ticks": None, "goalErrorM": []}
        with patch.object(bench, "_generate", side_effect=[project(42), project(43)]), \
                patch.object(bench, "_trial", side_effect=[timeout, {k: v for k, v in FAIL.items() if k != "failure"}]):
            experiment.run(self.root, self.policy, armature=self.home)
        report = diagnose(self.root)
        self.assertEqual(report["comparison"]["lost"], [42])
        self.assertEqual(report["comparison"]["changedFailure"], [43])
        timeout_group, unknown = report["groups"]
        self.assertIsNone(timeout_group["trials"][0]["failureTick"])
        self.assertIsNone(unknown["source"])
        self.assertIsNone(unknown["message"])
        (self.root / "v0001/policy.py").write_text("# edited")
        with self.assertRaisesRegex(ValueError, "Inconsistent"):
            diagnose(self.root)


class ImprovementTests(BenchmarkFixture):
    def setUp(self):
        super().setUp()
        from argparse import Namespace
        self.spec.write_text(json.dumps({**SPEC, "instruction": "Transfer every cube."}))
        self.root = self.home / "experiment"
        experiment.initialize(self.root, TASK, 2, self.home)
        self.args = Namespace(directory=self.root, armature=self.home, iterations=5, target=.9,
                              agent="codex", agent_command=None, max_trials=None, agent_timeout=5)

    def baseline(self, first=PASS, second=FAIL):
        with patch.object(bench, "_invoke", side_effect=[project(42), project(43), first, second]):
            experiment.run(self.root, self.policy, armature=self.home)

    def test_regression_stays_out_of_next_prompt_as_incumbent(self):
        from rah import improve
        self.baseline()
        proposals = [POLICY + "# regression", POLICY + "# winner"]
        scenes = [project(42), project(43)]
        with patch.object(improve, "_ask", side_effect=proposals) as ask, \
                patch.object(bench, "_invoke", side_effect=[*scenes, FAIL, PASS, *scenes, PASS, PASS]):
            result = improve.improve(self.args)
        self.assertEqual((result["stop"], result["selected"], result["trials"]), ("target", 3, 4))
        rejected, accepted = result["attempts"]
        self.assertEqual((rejected["decision"], rejected["lost"]), ("regression", [42]))
        self.assertEqual((accepted["parent"], accepted["decision"]), (1, "accepted"))
        prompt = json.loads(ask.call_args.args[1].removeprefix(improve._INSTRUCTIONS))
        self.assertEqual(prompt["policy"], POLICY)
        self.assertEqual(prompt["recent"][0]["decision"], "regression")
        self.assertNotIn("project", prompt)
        audit = self.root / result["directory"]
        self.assertIn("# winner", (audit / "attempt-02/change.diff").read_text())
        self.assertEqual(json.loads((audit / "summary.json").read_text()), result)
        with patch.object(improve, "_ask") as agent:
            self.assertEqual(improve.improve(self.args)["selected"], 3)
            agent.assert_not_called()

    def test_invalid_duplicate_and_expired_proposals_cost_attempts(self):
        from rah import improve
        self.baseline()
        self.args.iterations = 3
        with patch.object(improve, "_ask", side_effect=["import os", POLICY, subprocess.TimeoutExpired("test", 1)]):
            result = improve.improve(self.args)
        self.assertEqual(result["stop"], "iterations")
        self.assertEqual([a["decision"] for a in result["attempts"]], ["invalid", "duplicate", "agent-timeout"])
        self.assertEqual(result["trials"], 0)
        self.assertFalse((self.root / "v0002").exists())

    def test_trial_budget_and_tied_candidate(self):
        from rah import improve
        self.baseline()
        self.args.max_trials = 3
        with patch.object(improve, "_ask", return_value="\x60\x60\x60python\n" + POLICY + "# tie\n\x60\x60\x60"), \
                patch.object(bench, "_invoke", side_effect=[project(42), project(43), PASS, FAIL]):
            result = improve.improve(self.args)
        self.assertEqual((result["stop"], result["selected"], result["trials"]), ("trial-budget", 1, 2))
        self.assertEqual(result["attempts"][0]["decision"], "no-gain")
        self.assertEqual(improve._decision({42}, {43, 44}), "regression")

    def test_recordings_are_development_only(self):
        from rah import watch
        with self.assertRaises(bench.BenchError):
            bench.evaluate(TASK, self.policy, armature=self.home, verify=True, reference=self.ref,
                           audit_dir=self.audit, recordings={})
        self.assertFalse(self.audit.exists())
        frames = [{"tick": n} for n in range(PASS["ticks"] + 1)]
        self.baseline(dict(PASS, frames=frames))
        self.assertIsNone(watch._status(self.root)["comparison"]["heldOut"])
        self.assertEqual(watch._clip(self.root, 1, 42)["frames"], frames)
        self.assertEqual(watch._clip(self.root, 1, 43)["frames"], [])
        with self.assertRaises(ValueError):
            watch._clip(self.root, 1, 999)
        (self.root / "v0001/seed-42.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "Recording changed"):
            watch._clip(self.root, 1, 42)

    def test_custom_command_receives_stdin_in_fresh_directory(self):
        from rah import improve
        command = [sys.executable, "-c", "import os, sys; assert not os.listdir(); print(sys.stdin.read())"]
        self.assertEqual(improve._ask(command, "hello", 5), "hello")
