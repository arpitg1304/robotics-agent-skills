"""The compiler consumes small, typed features, never raw Pilot coordinates."""
import sys
import unittest
from pathlib import Path

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))
sys.path.insert(0, str(HARNESS.parent / "robot-env-protocol"))

from rah.demonstration import compile_policy


class DemonstrationTests(unittest.TestCase):
    skill = {"format": "armature-transfer-skill-v1", "order": [1, 0],
             "carryMmPerSecond": 60, "jawOffsetMm": 3}

    def test_relative_motion(self):
        source = compile_policy({**self.skill, "frames": ["PRIVATE"], "operator": "PRIVATE"})
        self.assertNotIn("PRIVATE", source)
        self.assertIn("range(len(goals) - 1, -1, -1)", source)
        self.assertIn('part["grip_width_m"] - 0.003', source)
        self.assertIn('p.read("tracker")', source)
        self.assertIn("tz], speed=0.12", source)
        alternate = compile_policy({**self.skill, "order": [0], "jawOffsetMm": 2, "carryMmPerSecond": 160})
        self.assertIn("range(len(goals))", alternate)
        self.assertIn('part["grip_width_m"] - 0.002', alternate)
        self.assertIn("tz], speed=0.16", alternate)

    def test_unsupported_features(self):
        for invalid in ({"format": "old"}, {"order": [2]}, {"jawOffsetMm": -1},
                        {"carryMmPerSecond": "120"}, {"jawOffsetMm": True}):
            with self.assertRaises(ValueError):
                compile_policy({**self.skill, **invalid})
