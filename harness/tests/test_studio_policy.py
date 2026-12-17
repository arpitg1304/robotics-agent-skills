"""Exercise the RAH policy channel against an actual Composer export."""
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))
sys.path.insert(0, str(HARNESS.parent / "robot-env-protocol"))

from rah.backend import Backend, BackendError, resolve_armature_home
from rah.live.session import run_policy
from rah.rig import Rig, load_rig, load_task
from rah.runner import blind_report


@unittest.skipUnless(shutil.which("node"), "Requires Node.js")
class StudioPolicyTests(unittest.TestCase):
    def setUp(self):
        try:
            home = resolve_armature_home()
        except BackendError as exc:
            self.skipTest(str(exc))
        if not (home / "src/authoring/policy-objective.js").exists():
            self.skipTest("Requires ARMATURE with placement-v1.")
        self.task = load_task(home / "examples/missed-grasp.json")
        self.manifest = load_rig("armature-panda-bench")

    def test_devices_and_idle(self):
        project = self.task["scene"]["studioProject"]
        # A protected distractor must not generate a target at its private starting pose.
        project["entities"].insert(0, dict(project["entities"][0], id="extra", role="distractor",
                                           position=[0.03, 0.02, 0.15]))
        with Backend(self.manifest["backend"]) as backend:
            rig = Rig(backend, self.manifest)
            rig._begin(self.task, 42)
            layout = rig.task["layout"]
            self.assertEqual(layout["objective"], "placement-v1")
            self.assertEqual(layout["goal"][0]["a"], "object_1")
            self.assertEqual(layout["parts"][1]["studio_id"], "part-1")
            self.assertEqual(layout["parts"][1]["dimensions_m"], [0.04] * 3)
            self.assertEqual([t["studio_id"] for t in layout["targets"]], ["target-1"])
            for private in ("studioProject", "stages", "assets", "results", "0.03, 0.02, 0.15"):
                self.assertNotIn(private, json.dumps(rig.task))
            self.assertFalse(rig.step(45)["done"])
            result = rig._finish()
            self.assertFalse(result["report"]["success"])
            self.assertEqual(result["replay"]["config"]["controller"], "external")
            with self.assertRaisesRegex(BackendError, "overridden"):
                rig._begin(dict(self.task, tolerance={"at_m": 1}), 42)
            project["robotId"] = "so101"
            with self.assertRaisesRegex(BackendError, "match the rig"):
                rig._begin(self.task, 42)

    def test_tracker_policy(self):
        self.assertEqual(self.task["seeds"], {"dev": [42]})
        with tempfile.TemporaryDirectory() as directory:
            summary = run_policy(self.manifest, self.task,
                                 str(HARNESS / "examples/tracker_pick_place/policy.py"),
                                 [42], Path(directory), headless=True, speed=0, step_mode=False,
                                 timeout_s=40, split="dev", note="", keep_open=False)
            report = summary["episodes"][0]
            self.assertTrue(report["success"], report)
            self.assertGreater(report["steps"], 31)
            self.assertEqual(report["studio"]["stable_ticks"], 15)
            self.assertTrue(all(c["pass"] for c in report["studio"]["results"][0]["checks"]))
            self.assertNotIn("studio", blind_report(report))

    def camera_task(self):
        path = resolve_armature_home() / "examples/camera-transfer.json"
        if not path.exists():
            self.skipTest("Requires project camera calibration support.")
        return load_task(path)

    def test_calibrated_views(self):
        from rah.live.session import STUDIO_BUILD

        task = self.camera_task()
        if not (resolve_armature_home() / STUDIO_BUILD).is_file():
            self.skipTest("Build Studio first.")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "policy.py"
            path.write_text("""
from rah import policy as p

def main(ctx):
    with p.step("calibration") as step:
        assert "tracker" not in ctx.devices
        assert "custom" not in ctx.devices
        assert "tracker_id" not in str(ctx.layout)
        assert "studioProject" not in str(ctx.task)
        assert ctx.part("object_0")["appearance"]["rgb_hex"] == "#488de8"
        assert ctx.devices["arm"]["joints"][0]["kinematic_speed_rad_s"] > 0
        assert ctx.devices["overhead"]["resolution"] == [640, 480]
        assert ctx.devices["wrist"]["mount"] == "hand"
        assert ctx.devices["wrist"]["resolution"] == [160, 120]
        try:
            p.look("custom")
        except p.PrimitiveError:
            pass
        else:
            raise AssertionError("unexpected camera access")
        wrist = p.look("wrist")
        assert len(wrist.depth) == 160 * 120 == len(wrist.segments)
        p.move_to([-0.2, 0.45, 0.0], speed=0.4)
        image = p.look("overhead")
        after = p.look("wrist")
        assert wrist.step == 0 < after.step == image.step
        assert wrist.world_from_optical != after.world_from_optical
        assert abs(image.K[0][0] - 717.284391) < 0.001
        assert [row[3] for row in image.world_from_optical[:3]] == [0.08, 1.12, 0]
        objects = p.objects(image)
        assert len(objects) == 1
        point = p.fit_box(objects[0].top_points()).centre
        assert abs(point[0] - 0.02) < 0.003 and abs(point[2]) < 0.003
# Stop after calibration. p.run would mirror another 60 simulated seconds.
main(p.connect())
""")
            summary = run_policy(load_rig("armature-panda-cameras"), task, str(path),
                                 [42], Path(directory), headless=True, speed=0, step_mode=False,
                                 timeout_s=180, split="dev", note="", keep_open=False)
            report = summary["episodes"][0]
            self.assertNotIn("app_error", report, report.get("app_error"))
            self.assertEqual(report["policy_steps"][0]["status"], "ok")

    def test_stale_capture_and_camera_permissions(self):
        from unittest.mock import Mock
        from rah.live.session import LiveSession, PolicyError

        task = self.camera_task()
        config = task["scene"]["studioProject"]
        session = LiveSession(load_rig("armature-panda-cameras"), task, Path("."),
                              headless=True, speed=0, step_mode=False)
        session._bind_cameras(config)
        session.rig = Mock(task={"control_hz": 30})
        session._state = Mock(return_value={"step": 31})
        f = 717.2843910582944
        view = {"camera": "overhead", "width": 640, "height": 480,
                "K": [[f, 0, 320], [0, f, 240], [0, 0, 1]], "stamp": 1, "step": 30}
        with self.assertRaisesRegex(PolicyError, "Stale"):
            session._check_capture("overhead", view)
        with self.assertRaisesRegex(PolicyError, "calibration"):
            session._check_capture("overhead", dict(view, width=320))
        config["cameras"]["cameras"][1]["enabled"] = False
        session._bind_cameras(config)
        with self.assertRaisesRegex(PolicyError, "No camera"):
            session._capture("wrist")
        config["cameras"]["cameras"][0]["enabled"] = False
        config["cameras"]["cameras"][2]["enabled"] = True
        with self.assertRaisesRegex(BackendError, "No enabled"):
            session._bind_cameras(config)
