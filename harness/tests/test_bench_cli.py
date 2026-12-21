"""Exercise public CLI boundaries from an unrelated working directory."""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent / "robot-env-protocol"))
from robot_env_protocol.adapters import resolve_armature_home
from robot_env_protocol.client import BackendError

TASK = "mixed-width-v1"


class BenchCliTests(unittest.TestCase):
    def call(self, *args, code=0, command="bench"):
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([sys.executable, ROOT / "bin/rah", command, *args],
                                    cwd=cwd, text=True, capture_output=True, timeout=90)
        self.assertEqual(result.returncode, code, (result.stdout, result.stderr))
        return json.loads(result.stdout)

    def test_experiment_history_errors_are_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for contents in (None, "{}", "truncated"):
                if contents is not None:
                    (root / "experiment.json").write_text(contents)
                result = self.call("history", root, command="experiment", code=2)
                self.assertIn("error", result)

    def test_discovery(self):
        self.assertIn(TASK, self.call("list")["tasks"])
        self.assertIn("shifted-blocks-v1", self.call("list")["tasks"])
        self.assertIn("error", self.call("describe", "unknown", code=2))
        with tempfile.TemporaryDirectory() as empty:
            self.assertIn("error", self.call("describe", TASK, "--armature", empty, code=2))

    @unittest.skipUnless(os.name == "posix" and shutil.which("node"), "Requires POSIX and Node")
    def test_public_starter_and_budget(self):
        try:
            home = resolve_armature_home()
        except BackendError as exc:
            self.skipTest(str(exc))
        if not (home / "benchmarks/generate.mjs").is_file():
            self.skipTest("Select an Armature checkout with mixed-width-v1")
        spec = self.call("describe", TASK, "--armature", home)
        policy = home / "scripts/studio-starter.py"
        args = ("run", TASK, "--armature", home, "--policy", policy, "--mode", "tracker")
        self.assertIn("error", self.call(*args, "--episodes", "0", code=2))
        score = self.call(*args, "--episodes", "1")
        self.assertEqual(score["split"], "dev")
        self.assertEqual(score["budgets"], spec["budgets"])
        self.assertEqual(score["policyHash"], hashlib.sha256(policy.read_bytes()).hexdigest())
        row, = score["rows"]
        self.assertEqual(row["seed"], spec["publicSeeds"][0])
        self.assertEqual(score["passed"], int(row["ok"]))
        self.assertLessEqual(row["reads"], spec["budgets"]["readBudget"])
        self.assertEqual(len(row["goalErrorM"]), 2)
        self.assertNotEqual(row["outcome"], "timeout")

    @unittest.skipUnless(os.name == "posix" and shutil.which("node"), "Requires POSIX and Node")
    def test_diagnose_lookup_failure_offline(self):
        try:
            home = resolve_armature_home()
        except BackendError as exc:
            self.skipTest(str(exc))
        if not (home / "benchmarks/generate.mjs").is_file():
            self.skipTest("Select an Armature checkout with mixed-width-v1")
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "experiment"
            policy = Path(tmp) / "draft.py"
            policy.write_text('from rah import policy as p\nctx = p.connect()\n'
                              'with p.step("Grasp") as s:\n    x = p.gripper(0.04)["missing"]\n')
            self.call("init", root, "--task", TASK, "--episodes", "1", "--armature", home,
                      command="experiment")
            self.call("run", root, "--policy", policy, "--armature", home, command="experiment")
            policy.unlink()
            report = self.call("diagnose", root, command="experiment")
            self.assertEqual(report["format"], "rah-diagnosis-v1")
            group, = report["groups"]
            self.assertEqual(group["step"], "Grasp")
            self.assertEqual(group["message"], "Invalid policy lookup")
            self.assertEqual(group["line"], 4)
            self.assertEqual(group["trials"][0]["seed"], 42)
            self.call("diagnose", root, "--version", "0", command="experiment", code=2)
