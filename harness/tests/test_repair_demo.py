"""Offline checks for the saved revision demo. Real trials use rah demo repair --check."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent / "robot-env-protocol")]

from rah import demo


class RepairTests(unittest.TestCase):
    def test_missing_or_modified_snapshots(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            starter = home / demo.REVISIONS[0][0]
            with self.assertRaisesRegex(ValueError, "matching Armature"):
                demo.prepare(home, home / "runs", False)
            starter.parent.mkdir()
            starter.write_text("changed")
            with self.assertRaisesRegex(ValueError, "matching Armature"):
                demo.prepare(home, home / "runs", False)
            self.assertFalse((home / "runs").exists())

    def test_require_recordings_and_real_gains(self):
        config = {"seeds": [42, 43, 44, 45]}
        revisions = [{"policyHash": digest, "version": index, "passed": count,
                      "gained": gains, "lost": []}
                     for index, ((_, _, digest), count, gains) in enumerate(
                         zip(demo.REVISIONS, [0, 3, 4], [[], [42, 44, 45], [43]]), 1)]
        with patch.object(demo.experiment, "_read", return_value=(config, revisions, None, None)), \
                patch.object(demo.watch, "_clip") as clip:
            clip.return_value = {"frames": [1], "row": {"failure": {"step": "Grasp"}}}
            self.assertEqual(demo.check(Path("."), config)["scores"], [0, 3, 4])
            revisions[1]["lost"] = [43]
            with self.assertRaisesRegex(ValueError, "regressions"):
                demo.check(Path("."), config)
            revisions[1]["lost"] = []
            clip.return_value = {"frames": []}
            with self.assertRaisesRegex(ValueError, "Missing replay"):
                demo.check(Path("."), config)
            revisions[1]["policyHash"] = "changed"
            with self.assertRaisesRegex(ValueError, "inputs changed"):
                demo.check(Path("."), config)


class RepairRuntimeTests(unittest.TestCase):
    def test_reject_old_node_before_fetch(self):
        runtime = demo.repair_runtime
        with patch.object(runtime.shutil, "which", return_value="/bin/tool"), \
                patch.object(runtime, "_run", return_value="v20.1.0") as run:
            with self.assertRaisesRegex(ValueError, "Node.js 22"):
                runtime.install()
            run.assert_called_once_with(None, "node", "--version", capture=True)

    def test_incomplete_build_never_published(self):
        runtime = demo.repair_runtime
        with tempfile.TemporaryDirectory() as folder, patch.object(runtime, "CACHE_HOME", Path(folder)), \
                patch.object(runtime.shutil, "which", return_value="/bin/tool"), \
                patch.object(runtime, "_run", return_value="v22.1.0") as run:
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                runtime.install()
            self.assertEqual(list((Path(folder) / "repair").iterdir()), [])
            self.assertTrue(any(call.args[2] == "fetch" and call.args[-1] == runtime.ARMATURE_REVISION
                                for call in run.call_args_list))

    def test_modified_cache_is_preserved(self):
        runtime = demo.repair_runtime
        with tempfile.TemporaryDirectory() as folder, patch.object(runtime, "CACHE_HOME", Path(folder)), \
                patch.object(runtime.shutil, "which", return_value="/bin/tool"), \
                patch.object(runtime, "_run", side_effect=["v22.1.0", "wrong revision"]):
            home = Path(folder) / "repair" / runtime.ARMATURE_REVISION
            (home / ".git").mkdir(parents=True)
            (home / "note").write_text("keep")
            with self.assertRaisesRegex(ValueError, "modified"):
                runtime.install()
            self.assertEqual((home / "note").read_text(), "keep")
