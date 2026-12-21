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
