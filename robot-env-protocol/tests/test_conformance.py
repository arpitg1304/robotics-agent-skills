"""The conformance checks catch broken backends, and the shipped adapters pass them.

Needs the MuJoCo adapter (`rah setup mujoco`); skipped without it.
"""

import json
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from robot_env_protocol.adapters import backend_command  # noqa: E402
from robot_env_protocol.client import BackendError  # noqa: E402
from robot_env_protocol.conformance import run  # noqa: E402

RIG = {"name": "conformance-panda", "robot": "panda", "backend": {"type": "mujoco"},
       "peripherals": {"tracker": {"rate_hz": 15, "noise_m": 0.0, "mount": {"xyz": [0.6, 0.5, 0.4], "rpy": [0, 0.785, 0]}}},
       "safety": {"workspace": {"frame": "world", "min": [-0.3, 0.0, -0.5], "max": [0.6, 0.7, 0.5]}}}

try:
    REAL = backend_command(RIG["backend"])
except BackendError:
    REAL = None


def statuses(rig):
    return {r.check: r.status for r in run(rig)}


@unittest.skipUnless(REAL, "MuJoCo adapter not installed (rah setup mujoco)")
class ConformanceTests(unittest.TestCase):
    def faulty(self, fault):
        argv = [sys.executable, str(HERE / "faulty_backend.py"), fault, *REAL]
        return statuses({**RIG, "backend": {"type": "command", "argv": argv}})

    def test_the_mujoco_adapter_conforms(self):
        result = statuses(RIG)
        self.assertNotIn("FAIL", result.values(), result)

    def test_ground_truth_in_a_device_reply_is_caught(self):
        self.assertEqual(self.faulty("leak")["reads"], "FAIL")

    def test_a_z_up_world_is_caught(self):
        self.assertEqual(self.faulty("z_up")["world_frame"], "FAIL")

    def test_nondeterminism_is_caught(self):
        self.assertEqual(self.faulty("noisy")["determinism"], "FAIL")

    def test_accepting_harness_only_scene_keys_is_caught(self):
        self.assertEqual(self.faulty("accepts_spawn")["refusals"], "FAIL")

    def test_a_claim_that_answers_is_caught(self):
        self.assertEqual(self.faulty("chatty_claim")["evaluator_channel"], "FAIL")


if __name__ == "__main__":
    unittest.main()
