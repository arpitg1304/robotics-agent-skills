"""Benchmark observation boundaries, including the real restricted worker."""
import json
import shutil
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

HARNESS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HARNESS), str(HARNESS.parent / "robot-env-protocol")]

from rah.backend import BackendError, resolve_armature_home
from rah.observations import PROFILES, benchmark_profile, tracker_context, tracker_sample
from rah.rig import load_rig
from rah.studio_policy import StudioSession, parse


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.manifest = load_rig(HARNESS / "rah/rigs/armature-panda-bench.json")
        self.envelope = dict(mode="tracker", compact=True, source="", project={}, readBudget=8)

    def test_only_supported_track_and_fixed_rig(self):
        self.assertIsNone(benchmark_profile({}, self.manifest))
        self.assertEqual(benchmark_profile(self.envelope, self.manifest).resets, 0)
        self.assertNotIn("tracker", PROFILES["vision"].devices)
        for override in ({"mode": "privileged"}, {"mode": "vision"}, {"mode": None}, {"mode": "unknown"},
                         {"reset": True}, {"compact": False}, {"readBudget": True}, {"readBudget": 65}):
            with self.subTest(override=override), self.assertRaises(ValueError):
                benchmark_profile({**self.envelope, **override}, self.manifest)
        for fields in ({"backend": {"type": "mujoco"}}, {"robot": "so101"},
                       {"peripherals": {"tracker": {}, "cameras": {}}}):
            with self.assertRaises(ValueError):
                benchmark_profile(self.envelope, {**self.manifest, **fields})

    def test_projection_suppresses_private_fields_at_every_level(self):
        def tagged(**values):
            return dict(values, internal="hidden")

        context = tagged(
            task=tagged(seed=1234, control_hz=30, step_budget=3600, studioProject="hidden", layout=tagged(
                frame="world", objective="placement-v1", clearance_height_m=.27, home_tcp=[0, .32, 0],
                targets=[tagged(name="target_0", position=[.1, .02, .2], studio_id="hidden")],
                parts=[tagged(name="object_0", tracker_id=0, dimensions_m=[.04]*3, grip_width_m=.04,
                              height_m=.04, position="hidden", studio_id="hidden")],
                goal=[tagged(rel="at", a="object_0", b="target_0", tolerance_m=.018, angle_deg=90)])),
            devices={
                "arm": tagged(type="serial_arm", control_hz=30),
                "gripper": tagged(type="parallel_jaw", unit="m", open=.08, closed=.037, lower=0,
                                  upper=.08, speed=.045),
                "tracker": tagged(type="object_tracker", frame="tracker", rate_hz=15, noise_m=.001,
                                  mount=tagged(xyz=[.6, .5, .4], rpy=[0, .78, 0])),
            })
        view = tracker_context(context)
        for private in ("hidden", "seed", "tolerance_m", "angle_deg", "studioProject"):
            self.assertNotIn(private, json.dumps(view))
        self.assertEqual(view["task"]["layout"]["targets"][0]["position"], [.1, .02, .2])
        self.assertEqual(view["task"]["layout"]["parts"][0]["grip_width_m"], .04)
        context["devices"]["tracker"]["noise_m"] = 0
        with self.assertRaises(ValueError):
            tracker_context(context)
        context["devices"]["tracker"]["noise_m"] = .001
        context["devices"]["camera"] = {}
        with self.assertRaises(ValueError):
            tracker_context(context)

    def test_samples_do_not_expose_exact_orientation_or_extra_fields(self):
        raw = {"stamp": 1, "frame": "tracker", "objects": [
            {"id": 0, "position": [.02, .05, .4], "orientation": [0, 1, 0, 0], "class": "hidden"}]}
        view = tracker_sample("tracker", raw)
        self.assertEqual(view["objects"], [{"id": 0, "position": [.02, .05, .4]}])
        for device, fields in (("arm", {"stamp", "position", "velocity", "tcp"}),
                               ("gripper", {"stamp", "position", "object_detected"})):
            sample = dict(dict.fromkeys(fields, 0), secret=True)
            self.assertEqual(set(tracker_sample(device, sample)), fields)

    def test_denies_before_backend_call(self):
        session = StudioSession(self.manifest, {}, HARNESS, headless=True, speed=0, step_mode=False)
        session.profile = PROFILES["tracker"]
        session.rig = Mock()
        for device in ("world", "studioFrame", "camera", "overhead", "reset"):
            with self.assertRaises(ValueError):
                session.op_read(device)
        self.assertFalse(session.rig.mock_calls)
        for op in ("reset", "claim", "capture", "look", "studioFrame"):
            with self.assertRaises(ValueError):
                session.call(op, {})
            with self.assertRaises(ValueError):
                parse(f"from rah import policy as p\np.{op}()")


@unittest.skipUnless(shutil.which("node"), "Requires Node.js")
class WorkerObservationTests(unittest.TestCase):
    def test_real_policy_and_restricted_reads(self):
        try:
            home = resolve_armature_home()
        except BackendError as exc:
            self.skipTest(str(exc))
        if not (home / "scripts/studio-starter.py").exists():
            self.skipTest("Requires ARMATURE Studio policy support.")
        request = dict(mode="tracker", compact=True, readBudget=1,
                       project=json.loads((home / "examples/missed-grasp.json").read_text()))

        def evaluate(source):
            data = subprocess.check_output([sys.executable, str(HARNESS / "rah/studio_policy.py")],
                                           input=json.dumps(dict(request, source=source)), text=True, timeout=30)
            result = json.loads(data)
            self.assertEqual(set(result), {"ok", "ticks", "reads", "goalErrorM", "outcome",
                                           "failure", "stableTicks", "checksPassed"}, result)
            return result

        starter = (home / "scripts/studio-starter.py").read_text()
        passed = evaluate(starter)
        self.assertTrue(passed["ok"])
        self.assertEqual(passed["stableTicks"], 15)
        self.assertEqual(passed["checksPassed"], [True])
        self.assertIsNone(passed["failure"])
        prefix = "from rah import policy as p\nctx = p.connect()\n"
        failed = evaluate(prefix + 'with p.step("Grasp") as s:\n    s.require("Holding", False)')
        self.assertEqual(failed["failure"], {"line": 4, "step": "Grasp", "tick": 0,
                                             "error": "Grasp: Holding did not hold"})
        for expression in ('p.read("world")', 'ctx.layout["goal"][0]["tolerance_m"]',
                           'p.read("tracker")["objects"][0]["orientation"]'):
            with self.subTest(expression=expression):
                denied = evaluate(prefix + expression)
                self.assertEqual(denied["outcome"], "policy-error")
                self.assertIsNone(denied["failure"])
        repeated = evaluate(prefix + 'p.read("tracker")\np.read("tracker")')
        self.assertEqual((repeated["outcome"], repeated["reads"]), ("read-limit", 1))
