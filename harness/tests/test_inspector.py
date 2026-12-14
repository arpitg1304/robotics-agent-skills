"""Evaluator-only diagnostics and the scattered bench regression."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))
sys.path.insert(0, str(HARNESS.parent / "robot-env-protocol"))

from rah.backend import BackendError, resolve_mujoco
from rah.live.inspector import build_inspection
from rah.live.inspection_io import inspection_path
from rah.live.session import run_policy
from rah.rig import load_rig, load_task


class InspectionTests(unittest.TestCase):
    def test_rigid_rotation_is_not_slip(self):
        def row(i, q, pos, held):
            return dict(robot="panda", modelHash="abc", step=i, stamp=i/30, heldObject=held,
                        links=[dict(name="hand", position=[0, 0, 0], quaternion=q)],
                        objects=[dict(name="part", position=pos)], mark="turn", gripperOpen=not held,
                        target=[0, 0], q=[0], contacts=[])
        r = math.sqrt(.5)
        frames = [row(0, [0, 0, 0, 1], [1, 0, 0], "part"),
                  row(1, [0, 0, r, r], [0, 1, 0], "part"),
                  row(2, [0, 0, r, r], [0, 1, 0], None)]
        result = build_inspection(frames, {"outcome": "test"}, seed=1)
        self.assertAlmostEqual(result["frames"][1]["slipM"], 0)
        self.assertEqual(result["findings"][0]["kind"], "release")
        self.assertNotIn("slipM", frames[1])
        with self.assertRaises(ValueError):
            build_inspection(frames[::2], {}, seed=1)

    def test_sealed_seed_six(self):
        try:
            resolve_mujoco({"type": "mujoco"})
        except BackendError as error:
            self.skipTest(str(error))
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / "trial"
            result = run_policy(load_rig("mujoco-panda-bench"), load_task("stack-scattered"),
                                str(HARNESS / "examples/tracker_pick_place/policy.py"), [6], run,
                                headless=True, speed=0, step_mode=False, timeout_s=120, split="dev",
                                note="", keep_open=False, inspection=True, blind=True)
            self.assertFalse(list(run.rglob("*.inspection.*")))
            self.assertNotIn("jawLoadsN", json.dumps(result))
            record = json.loads(inspection_path(run, 6).read_text())
            self.assertEqual(record["audience"], "evaluator")
            self.assertEqual(record["focusStep"], 374)
            event = record["findings"][0]
            self.assertEqual((event["acquiredStep"], event["object"]), (354, "object_0"))
            self.assertFalse(event["gripperOpen"])
            self.assertGreater(event["dropM"], 0.02)
            self.assertEqual(min(event["jawLoadsN"]), 0)
            self.assertTrue(all(event["previousJawLoadsN"]))
            self.assertEqual(len(record["frames"]), 1801)
            self.assertTrue(record["marks"])
            self.assertTrue(record["uncertainty"])
