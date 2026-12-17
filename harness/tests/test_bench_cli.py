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
    def call(self, *args, code=0):
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([sys.executable, ROOT / "bin/rah", "bench", *args],
                                    cwd=cwd, text=True, capture_output=True, timeout=90)
        self.assertEqual(result.returncode, code, (result.stdout, result.stderr))
        return json.loads(result.stdout)

    def test_discovery(self):
        self.assertIn(TASK, self.call("list")["tasks"])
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
