"""Tests of the protocol package that need no simulator: scene expansion.

Run from this directory: python3 -m unittest discover -s tests
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

PLAIN = {"task": "transfer", "object": "blocks", "objectCount": 3, "randomize": True, "maxSteps": 1800}
SCATTERED = {
    **PLAIN,
    "spawn": {"kind": "scatter", "region": {"panda": {"x": [-0.1, 0.16], "z": [-0.26, 0.26]}},
              "min_gap_m": 0.02, "clear_of_targets_m": 0.04},
    "vary": {"friction": [0.5, 1.0], "mass": [0.04, 0.12]},
}
class SceneGenerationTests(unittest.TestCase):
    def test_mulberry32_matches_javascript(self):
        from robot_env_protocol.scenes import mulberry32
        # Values from the JavaScript implementation (Node), including a negative seed.
        random = mulberry32(1 * 104729 + 7)
        self.assertEqual([random() for _ in range(3)], [0.02281024307012558, 0.2442445911001414, 0.5161084483843297])
        random = mulberry32(-3 * 104729 + 7)
        self.assertEqual([random() for _ in range(2)], [0.769904573680833, 0.44551387964747846])

    def test_expansion_is_per_seed_and_validated(self):
        from robot_env_protocol.scenes import SceneError, expand_scene
        layout = {"parts": [{"grip_width_m": 0.04}] * 3, "targets": [{"position": [0.23, 0.02, z]} for z in (-0.17, 0, 0.17)]}
        scene = SCATTERED
        a = expand_scene(scene, 5, "panda", lambda base: layout)
        b = expand_scene(scene, 5, "panda", lambda base: layout)
        c = expand_scene(scene, 6, "panda", lambda base: layout)
        self.assertEqual(a, b)
        self.assertNotEqual(a["spawnPositions"], c["spawnPositions"])
        self.assertNotIn("spawn", a)
        self.assertNotIn("vary", a)
        with self.assertRaisesRegex(SceneError, "no entry for robot 'ur5e'"):
            expand_scene(scene, 5, "ur5e", lambda base: layout)
        plain = PLAIN
        self.assertEqual(expand_scene(plain, 5, "panda", lambda base: 1 / 0), plain)  # no backend call needed
