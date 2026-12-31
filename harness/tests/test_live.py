"""Tests for `rah live`: camera captures, the policy library and an end-to-end online run.

The end-to-end tests need an ARMATURE checkout with the studio built (`npm run build`), Node.js
and Chrome; they are skipped otherwise.

Run from the harness directory: python3 -m unittest discover -s tests
"""

import array
import io
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
import zipfile
import zlib
from pathlib import Path

HARNESS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HARNESS))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "robot-env-protocol"))

from rah import policy as p  # noqa: E402
from rah.backend import BackendError, resolve_armature_home  # noqa: E402
from rah.live.camera import add_noise, decode_capture, png_pixels  # noqa: E402
from rah.cli import main as rah_main  # noqa: E402
from rah.live.session import STUDIO_BUILD, LiveSession, run_policy  # noqa: E402
from rah.rig import load_rig, load_task  # noqa: E402
from rah.runner import is_policy_program  # noqa: E402


def make_png(width, height, rgb):
    """A minimal RGB PNG with one colour per pixel given as a list of (r, g, b)."""
    raw = b"".join(b"\x00" + bytes(c for px in rgb[y * width:(y + 1) * width] for c in px) for y in range(height))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def make_bundle(ids, width, height):
    labels = [
        {"id": 0, "label": "background / no surface"},
        {"id": 2, "label": "static scenery and fixtures"},
        {"id": 1, "label": "Franka Panda", "kind": "robot", "worldPosition": [0, 0, 0]},
        {"id": 100, "label": "blocks 1", "kind": "task-object", "worldPosition": [0.1, 0.02, 0.2]},
        {"id": 101, "label": "blocks 2", "kind": "task-object", "worldPosition": [0.3, 0.02, 0.1]},
        {"id": 7, "label": "Fixture", "kind": "fixture", "worldPosition": [1, 1, 1]},
    ]
    metadata = {
        "simulationStep": 12, "timestamp": 0.4, "instances": {"labels": labels},
        "cameras": [{"id": "overhead", "width": width, "height": height,
                     "K": [[100, 0, width / 2], [0, 100, height / 2], [0, 0, 1]],
                     "worldFromOptical": [[1, 0, 0, 0], [0, -1, 0, 1], [0, 0, -1, 0], [0, 0, 0, 1]]}],
    }
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as bundle:
        bundle.writestr("metadata.json", json.dumps(metadata))
        bundle.writestr("instances.u32", array.array("I", ids).tobytes())
        bundle.writestr("depth.f32", array.array("f", [1.0] * len(ids)).tobytes())
        bundle.writestr("rgb.png", make_png(width, height, [(10, 20, 30)] * len(ids)))
    return buffer.getvalue()


class CameraTests(unittest.TestCase):
    def test_capture_hides_labels_poses_and_object_identity(self):
        view = decode_capture(make_bundle([0, 2, 1, 100, 101, 7], 3, 2), seed=1)
        text = json.dumps({k: v for k, v in view.items() if not isinstance(v, bytes)})
        for secret in ("worldPosition", "blocks", "Panda", "label"):
            self.assertNotIn(secret, text)
        segments = array.array("I")
        segments.frombytes(view["segments"])
        self.assertEqual(list(segments[:3]), [0, 2, 1])
        self.assertEqual(sorted(segments[3:5]), [10, 11])  # objects: anonymous IDs
        self.assertEqual(segments[5], 2)  # fixtures fold into scenery
        self.assertEqual(view["K"][0][0], 100)

    def test_object_ids_are_shuffled_per_episode_but_stable_within_one(self):
        ids = [100, 101] + [0] * 4
        first = [decode_capture(make_bundle(ids, 3, 2), seed=s)["segments"][:8] for s in range(1, 9)]
        self.assertGreater(len(set(first)), 1, "IDs never change across seeds, so they leak identity")
        again = decode_capture(make_bundle(ids, 3, 2), seed=3)["segments"][:8]
        self.assertEqual(first[2], again)

    def test_png_round_trip(self):
        pixels = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (9, 8, 7)]
        width, height, channels, data = png_pixels(make_png(2, 2, pixels))
        self.assertEqual((width, height, channels), (2, 2, 3))
        self.assertEqual([tuple(data[i:i + 3]) for i in range(0, 12, 3)], pixels)


def make_view(width, height, segments, colours, depth=1.0):
    view = p.View("overhead", width, height, [[200, 0, width / 2], [0, 200, height / 2], [0, 0, 1]],
                  [[1, 0, 0, 0.0], [0, 0, -1, 1.0], [0, 1, 0, 0.0], [0, 0, 0, 1]], 0,
                  array.array("f", [depth] * (width * height)), array.array("I", segments), b"")
    view._rgb = bytes(c for px in colours for c in px)
    return view


class PolicyHelperTests(unittest.TestCase):
    def test_projection_round_trip(self):
        view = make_view(8, 6, [0] * 48, [(0, 0, 0)] * 48)
        world = view.pixel_to_world(5, 2, 0.75)
        u, v = view.world_to_pixel(world)
        self.assertAlmostEqual(u, 5, places=6)
        self.assertAlmostEqual(v, 2, places=6)
        self.assertAlmostEqual(world[1], 1.0 - 0.75)  # camera at y = 1 looking down

    def test_assign_by_colour_uses_hue_and_each_segment_once(self):
        # Washed-out renderings of terracotta, blue and green: far in RGB, close in hue.
        segments = [10] * 4 + [11] * 4 + [12] * 4
        colours = [(237, 182, 148)] * 4 + [(195, 220, 232)] * 4 + [(220, 229, 197)] * 4
        view = make_view(4, 3, segments, colours)
        found = p.assign_by_colour(p.objects(view, min_pixels=1),
                                   {"a": "#db7757", "b": "#76b7e6", "c": "#b5d47a"})
        self.assertEqual([found[n][0].id for n in "abc"], [10, 11, 12])
        self.assertTrue(all(found[n][1] < 25 for n in "abc"))

    def test_missing_object_is_reported_not_invented(self):
        view = make_view(2, 2, [10] * 4, [(237, 182, 148)] * 4)
        found = p.assign_by_colour(p.objects(view, min_pixels=1), {"a": "#db7757", "b": "#76b7e6"})
        self.assertIsNotNone(found["a"][0])
        self.assertIsNone(found["b"][0])

    def test_objects_exclude_robot_and_scenery(self):
        view = make_view(3, 1, [1, 2, 10], [(0, 0, 0)] * 3)
        self.assertEqual([s.id for s in p.objects(view, min_pixels=1)], [10])

    def test_mount_to_world_matches_the_descriptor_convention(self):
        # A sensor 1 m up, pitched 90 degrees about Y: its +X axis points down in the world.
        world = p.mount_to_world({"xyz": [0, 0, 1], "rpy": [0, math.pi / 2, 0]}, [0.25, 0, 0])
        for got, want in zip(world, [0, 0, 0.75]):
            self.assertAlmostEqual(got, want)
        self.assertEqual(p.mount_to_world({}, [1, 2, 3]), [1, 2, 3])

    def test_fit_box_and_top_points(self):
        box = p.fit_box([[0, 0, 0], [0.04, 0.02, 0.04], [0.02, 0.01, 0.02]], trim=0)
        self.assertEqual(box.centre, [0.02, 0.01, 0.02])
        self.assertIsNone(p.fit_box([]))
        self.assertAlmostEqual(p.horizontal_distance([0, 5, 0], [3, 9, 4]), 5)
        self.assertLess(p.hue_difference((255, 0, 0), (255, 10, 0)), 5)
        self.assertAlmostEqual(p.hue_difference((255, 0, 0), (0, 255, 255)), 180)


class ExportTests(unittest.TestCase):
    def make_run(self, root):
        run = root / "runs" / "r1"
        episode = run / "episode-7"
        (episode / "keyframes").mkdir(parents=True)
        (episode / "frames").mkdir()
        same = make_png(1, 1, [(1, 2, 3)])
        (episode / "keyframes" / "000-before.png").write_bytes(same)
        (episode / "keyframes" / "000-after.png").write_bytes(same)
        (episode / "keyframes" / "001-after.png").write_bytes(make_png(1, 1, [(9, 9, 9)]))
        (episode / "frames" / "000006.jpg").write_bytes(b"jpeg")
        steps = [
            {"name": "locate", "status": "ok", "checks": {}, "begin": {"step": 0}, "end": {"step": 0},
             "keyframe_before": {"file": "episode-7/keyframes/000-before.png"},
             "keyframe_after": {"file": "episode-7/keyframes/000-after.png"}},
            {"name": "grasp", "status": "failed", "checks": {"holding": {"ok": False}}, "begin": {"step": 0},
             "end": {"step": 12}, "keyframe_before": None,
             "keyframe_after": {"file": "episode-7/keyframes/001-after.png"}},
        ]
        (episode / "steps.jsonl").write_text("\n".join(json.dumps(s) for s in steps) + "\n")
        report = {"rig": "rig", "task": "task", "instruction": "Do it.", "app": "/secret/home/policy.py",
                  "app_digest": "abc", "split": "dev", "backend": {"backend": "armature", "home": "/secret/home"},
                  "episodes": [{"seed": 7, "outcome": "app_error", "success": False, "progress": 0.1, "goal": [],
                                "app_error": "Traceback /secret/home", "steps": 12}]}
        (run / "report.json").write_text(json.dumps(report))
        return run

    def test_export_writes_a_self_contained_page_without_local_paths(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            page = export(run, Path(tmp) / "site")
            site = page.parent
            replay_text = (site / "replay.json").read_text()
            replay = json.loads(replay_text)
            self.assertEqual(replay["report"]["outcome"], "app_error")
            self.assertEqual([s["name"] for s in replay["steps"]], ["locate", "grasp"])
            self.assertNotIn("/secret", replay_text)
            self.assertEqual(replay["frames"], [{"tick": 6, "file": "frames/000006.jpg"}])
            # Identical keyframes are stored once; every referenced file exists.
            self.assertEqual(len(list((site / "keyframes").glob("*.png"))), 2)
            for step in replay["steps"]:
                for key in ("keyframe_before", "keyframe_after"):
                    if step[key]:
                        self.assertTrue((site / step[key]["file"]).is_file())
            self.assertIn("rah replay", page.read_text())

    def test_export_ignores_stale_episode_directories(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            report = json.loads((run / "report.json").read_text())
            report["episodes"][0]["success"] = True
            (run / "report.json").write_text(json.dumps(report))
            stale = run / "episode-1"
            stale.mkdir()
            (stale / "steps.jsonl").write_text("{}\n")
            page = export(run, Path(tmp) / "site")
            replay = json.loads((page.parent / "replay.json").read_text())
            self.assertEqual(replay["report"]["seed"], 7)
            with self.assertRaisesRegex(BackendError, "seed 1"):
                export(run, Path(tmp) / "stale", seed=1)

    def test_export_skips_episode_without_step_records(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            report = json.loads((run / "report.json").read_text())
            report["episodes"].insert(0, {"seed": 1, "success": False})
            (run / "report.json").write_text(json.dumps(report))
            (run / "episode-1").mkdir()
            page = export(run, Path(tmp) / "site")
            replay = json.loads((page.parent / "replay.json").read_text())
            self.assertEqual(replay["report"]["seed"], 7)
            with self.assertRaisesRegex(BackendError, "seed 1"):
                export(run, Path(tmp) / "incomplete", seed=1)

    def test_export_requires_at_least_one_episode_with_step_records(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            (run / "episode-7" / "steps.jsonl").unlink()
            with self.assertRaisesRegex(BackendError, "No episodes with step records"):
                export(run, Path(tmp) / "site")

    def test_export_prefers_reported_failure_over_lower_success_seed(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            report = json.loads((run / "report.json").read_text())
            report["episodes"].insert(0, {"seed": 1, "success": True})
            (run / "report.json").write_text(json.dumps(report))
            (run / "episode-1").mkdir()
            (run / "episode-1" / "steps.jsonl").write_text("")
            page = export(run, Path(tmp) / "site")
            replay = json.loads((page.parent / "replay.json").read_text())
            self.assertEqual(replay["report"]["seed"], 7)
            page = export(run, Path(tmp) / "explicit", seed=1)
            replay = json.loads((page.parent / "replay.json").read_text())
            self.assertEqual(replay["report"]["seed"], 1)

    def test_export_reports_a_missing_seed(self):
        from rah.export import export

        with tempfile.TemporaryDirectory() as tmp:
            run = self.make_run(Path(tmp))
            with self.assertRaisesRegex(BackendError, "seed 3"):
                export(run, Path(tmp) / "site", seed=3)


TRACKER_POLICY = '''
from rah import policy as p

def main(ctx):
    tracker = ctx.devices["tracker"]
    with p.step("read tracker") as s:
        sample = p.read("tracker")
        world = p.mount_to_world(tracker["mount"], sample["objects"][0]["position"])
        p.claim("object_position", id=0, position=world)
        s.result["world"] = world
        s.check("on the bench", abs(world[1] - 0.02) < 0.01, y=world[1])
    with p.step("move") as s:
        r = p.move_to([world[0], ctx.layout["clearance_height_m"], world[2]])
        s.require("converged", r["converged"], error_m=r["error_m"])

p.run(main)
'''


def quiet_rah(*argv):
    """Run the CLI without its output cluttering the test log."""
    import contextlib
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return rah_main(list(argv))


def bridge_available():
    try:
        resolve_armature_home()
    except BackendError:
        return False
    return bool(shutil.which("node"))


class ProgramKindTests(unittest.TestCase):
    def test_policies_are_told_from_apps_by_their_import(self):
        with tempfile.TemporaryDirectory() as tmp:
            cases = {
                "from rah import policy as p\np.run(lambda ctx: None)\n": True,
                "import rah.policy\n": True,
                "from rah.policy import step\n": True,
                "def run(rig):\n    rig.step(1)\n": False,
                "from rah import Rig\ndef run(rig): pass\n": False,
                "def broken(:\n": False,
            }
            for i, (source, expected) in enumerate(cases.items()):
                path = Path(tmp) / f"program{i}.py"
                path.write_text(source)
                self.assertEqual(is_policy_program(path), expected, source)

    def test_init_writes_a_policy_by_default(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(quiet_rah("init", f"{tmp}/a", "--rig", "armature-panda-bench", "--task", "stack-blocks"), 0)
            self.assertTrue(is_policy_program(Path(tmp) / "a" / "policy.py"))
            compile((Path(tmp) / "a" / "policy.py").read_text(), "policy.py", "exec")
            self.assertEqual(quiet_rah("init", f"{tmp}/b", "--rig", "armature-panda-bench", "--task", "stack-blocks",
                                       "--app"), 0)
            self.assertFalse(is_policy_program(Path(tmp) / "b" / "app.py"))


@unittest.skipUnless(bridge_available(), "needs an ARMATURE checkout (set ARMATURE_HOME) and Node.js")
class BatchPolicyTests(unittest.TestCase):
    """Policies in batch mode on a tracker rig: no browser, so this runs wherever the bridge does."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.policy = self.tmp / "policy.py"
        self.policy.write_text(TRACKER_POLICY)
        self.rig = load_rig("armature-panda-bench")
        self.task = load_task("transfer-blocks")

    def test_policy_runs_without_a_browser_and_in_parallel(self):
        summary = run_policy(self.rig, self.task, str(self.policy), [3, 1, 2], self.tmp / "runs" / "one",
                             headless=True, speed=0, step_mode=False, timeout_s=60, split="dev", note="t",
                             keep_open=False, jobs=3)
        self.assertEqual(summary["mode"], "batch")
        self.assertEqual([e["seed"] for e in summary["episodes"]], [3, 1, 2])  # the order asked for
        for episode in summary["episodes"]:
            self.assertEqual([s["status"] for s in episode["policy_steps"]], ["ok", "ok"])
            self.assertEqual(episode["beliefs"]["wrong"], 0)
            self.assertLess(episode["beliefs"]["max_position_error_m"], 0.005)
            self.assertNotIn("capture_calls", episode["timing"])  # nothing was rendered
            steps = (self.tmp / "runs" / "one" / f"episode-{episode['seed']}" / "steps.jsonl").read_text()
            self.assertIn("read tracker", steps)
        self.assertEqual(len((self.tmp / "runs" / "ledger.jsonl").read_text().splitlines()), 1)

    def test_rah_run_takes_a_policy_as_its_program(self):
        code = quiet_rah("run", str(self.policy), "--rig", "armature-panda-bench", "--task", "transfer-blocks",
                         "--seeds", "1", "--out", str(self.tmp / "runs" / "cli"))
        report = json.loads((self.tmp / "runs" / "cli" / "report.json").read_text())
        self.assertEqual(code, 1)  # the test policy moves but does not solve the task
        self.assertEqual(report["mode"], "batch")
        self.assertEqual(report["episodes"][0]["first_failed_step"], None)

    def test_blind_run_seals_ground_truth(self):
        runs = self.tmp / "runs"
        code = quiet_rah("run", str(self.policy), "--rig", "armature-panda-bench", "--task", "transfer-blocks",
                         "--seeds", "1", "2", "--blind", "--out", str(runs / "b"))
        self.assertEqual(code, 1)
        visible = (runs / "b" / "report.json").read_text()
        for leak in ("goal_error_m", "progress", "beliefs", "events", "milestones", "off_target"):
            self.assertNotIn(leak, visible)
        report = json.loads(visible)
        self.assertTrue(report["blind"])
        self.assertIn(report["episodes"][0]["outcome"], ("failed", "out_of_budget", "returned_early"))
        trace = (runs / "b" / "episode-1" / "trace.jsonl").read_text().splitlines()
        self.assertNotIn("objects", json.loads(trace[0]))
        self.assertIn("tcp", json.loads(trace[0]))
        self.assertEqual(list((runs / "b").glob("*.replay.json")), [])
        ledger = json.loads((runs / "ledger.jsonl").read_text())
        self.assertTrue(ledger["blind"])
        self.assertNotIn("mean_progress", ledger)
        sealed = runs / ".sealed" / "b"
        full = json.loads((sealed / "report.json").read_text())
        self.assertIn("goal_error_m", full["episodes"][0])
        self.assertIn("objects", json.loads((sealed / "episode-1" / "trace.jsonl").read_text().splitlines()[0]))
        self.assertTrue((sealed / "episode-1.replay.json").is_file())
        self.assertTrue((runs / ".sealed" / "ledger.jsonl").is_file())

    def test_coarse_closing_still_reports_the_contact(self):
        """The default increment outruns the jaw; the primitive must wait for it before saying "nothing"."""
        self.policy.write_text(
            "from rah import policy as p\n"
            "def main(ctx):\n"
            "    part, tracker = ctx.part('object_0'), ctx.devices['tracker']\n"
            "    with p.step('grasp') as s:\n"
            "        seen = next(o for o in p.read('tracker')['objects'] if o['id'] == part['tracker_id'])\n"
            "        x, y, z = p.mount_to_world(tracker['mount'], seen['position'])\n"
            "        p.gripper(ctx.devices['gripper']['open'])\n"
            "        p.move_to([x, ctx.layout['clearance_height_m'], z], speed=0.25)\n"
            "        p.move_to([x, y, z], speed=0.15)\n"
            "        r = p.close_until_contact()\n"
            "        s.result['contact_at'] = r['contact_at']\n"
            "        s.result['holding'] = r['state']['holding']\n"
            "p.run(main)\n")
        summary = run_policy(self.rig, self.task, str(self.policy), [1], self.tmp / "runs" / "grip", headless=True,
                             speed=0, step_mode=False, timeout_s=60, split="dev", note="t", keep_open=False)
        self.assertEqual(summary["episodes"][0]["policy_steps"][0]["status"], "ok")
        records = [json.loads(line) for line in
                   (self.tmp / "runs" / "grip" / "episode-1" / "steps.jsonl").read_text().splitlines()]
        result = next(r for r in records if r.get("name") == "grasp" and "result" in r)["result"]
        self.assertTrue(result["holding"])
        self.assertIsNotNone(result["contact_at"])
        self.assertLess(result["contact_at"], 0.045)   # the 40 mm block, not the open jaw

    def test_camera_look_is_refused_on_a_rig_without_cameras(self):
        self.policy.write_text("from rah import policy as p\n"
                               "def main(ctx):\n"
                               "    with p.step('look'):\n"
                               "        p.look('overhead')\n"
                               "p.run(main)\n")
        summary = run_policy(self.rig, self.task, str(self.policy), [1], self.tmp / "runs" / "two", headless=True,
                             speed=0, step_mode=False, timeout_s=60, split="dev", note="t", keep_open=False)
        step = summary["episodes"][0]["policy_steps"][0]
        self.assertEqual(step["status"], "error")
        self.assertIn("no cameras", summary["episodes"][0]["app_error"])


def live_available():
    try:
        home = resolve_armature_home()
    except BackendError:
        return False
    return (home / STUDIO_BUILD).is_file() and bool(shutil.which("node"))


POLICY = '''
from rah import policy as p

def main(ctx):
    assert "tracker_id" not in str(ctx.layout["parts"]), "tracker ids must not reach a camera policy"
    with p.step("look", camera="overhead") as s:
        p.move_to([-0.2, 0.45, 0.0], speed=0.4)
        view = p.look("overhead")
        found = p.objects(view)
        s.result["objects"] = len(found)
        s.result["max_id"] = max(view.segments)
        s.check("three objects", len(found) == 3)
        wrist = p.look("wrist")
        s.result["wrist_pixels"] = wrist.width * wrist.height
        s.show_point("first", p.centroid(found[0].world_points()))
    with p.step("fail on purpose") as s:
        s.require("impossible", False, value=1)

p.run(main)
'''


REQUIRE_LIVE = os.environ.get("RAH_REQUIRE_LIVE") == "1"


@unittest.skipUnless(REQUIRE_LIVE or live_available(), "needs ARMATURE with the studio built (npm run build), Node.js and Chrome")
class LiveEndToEndTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.policy = self.tmp / "policy.py"
        self.policy.write_text(POLICY)
        self.rig = load_rig("armature-panda-cameras")
        self.task = load_task("transfer-blocks")

    def run_live(self, **kwargs):
        try:
            return run_policy(self.rig, self.task, str(self.policy), [1], self.tmp / "runs" / "one", headless=True,
                              speed=0, timeout_s=120, split="dev", note="test", keep_open=False, **kwargs)
        except BackendError as error:
            if not REQUIRE_LIVE and "did not connect" in str(error):
                self.skipTest(f"no usable Chrome: {error}")
            raise

    def test_policy_runs_online_with_camera_perception_and_recorded_steps(self):
        summary = self.run_live(step_mode=False, keyframes=True)
        report = summary["episodes"][0]
        self.assertEqual(summary["mode"], "batch")
        self.assertGreater(report["timing"]["capture_calls"], 2, report.get("app_error"))
        self.assertEqual([s["name"] for s in report["policy_steps"]], ["look", "fail on purpose"], report.get("app_error"))
        self.assertEqual(report["policy_steps"][1]["status"], "failed")
        self.assertEqual(report["first_failed_step"], "fail on purpose")
        self.assertEqual(report["outcome"], "app_error")
        episode = self.tmp / "runs" / "one" / "episode-1"
        steps = [json.loads(line) for line in (episode / "steps.jsonl").read_text().splitlines()]
        look = steps[0]
        self.assertEqual(look["result"]["objects"], 3)
        self.assertLess(look["result"]["max_id"], 100, "studio instance IDs leaked to the policy")
        self.assertTrue(look["checks"]["three objects"]["ok"])
        self.assertEqual(look["overlays"][0]["type"], "point")
        self.assertGreater(look["end"]["step"], look["begin"]["step"])
        for key in ("keyframe_before", "keyframe_after"):
            self.assertTrue((self.tmp / "runs" / "one" / look[key]["file"]).stat().st_size > 1000)
        ledger = json.loads((self.tmp / "runs" / "ledger.jsonl").read_text().splitlines()[-1])
        self.assertEqual(ledger["mode"], "batch")

    def test_step_mode_holds_each_step_until_released(self):
        session = LiveSession(self.rig, self.task, self.tmp / "runs" / "two", headless=True, speed=0, step_mode=True)
        try:
            url = session.start()
        except BackendError as error:
            if REQUIRE_LIVE or "did not connect" not in str(error):
                raise
            self.skipTest(f"no usable Chrome: {error}")
        self.addCleanup(session.close)
        result = {}
        worker = threading.Thread(
            target=lambda: result.update(session.run_episode(1, [sys.executable, str(self.policy)], self.tmp, 120)))
        worker.start()

        def wait_for(kind, count):
            for _ in range(600):
                if sum(e["type"] == kind for e in session.events_since(0)) >= count:
                    return True
                time.sleep(0.1)
            return False

        def control(action):
            request = urllib.request.Request(url + "api/control", data=json.dumps({"action": action}).encode(),
                                             headers={"Content-Type": "application/json"})
            urllib.request.urlopen(request).read()

        self.assertTrue(wait_for("waiting", 1), "policy was not held before its first step")
        self.assertEqual(sum(e["type"] == "step_begin" for e in session.events_since(0)), 0)
        control("step")
        self.assertTrue(wait_for("waiting", 2), "policy was not held before its second step")
        self.assertEqual(sum(e["type"] == "step_end" for e in session.events_since(0)), 1)
        control("run")
        worker.join(120)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(result["report"]["policy_steps"]), 2)


if __name__ == "__main__":
    unittest.main()


class CameraNoiseTests(unittest.TestCase):
    def view(self):
        w, h = 64, 48
        depth = array.array("f", [0.8] * (w * h))
        ids = array.array("I", [0] * (w * h))
        for v in range(10, 30):
            for u in range(20, 40):
                depth[v * w + u], ids[v * w + u] = 0.76, 10
        return {"width": w, "height": h, "depth": depth.tobytes(), "segments": ids.tobytes()}

    def test_noise_is_deterministic_per_capture(self):
        noise = {"depth_sigma_m": 0.002, "dropout": 0.05, "segment_edge_px": 1}
        a = add_noise(self.view(), noise, seed=3, capture=0)
        b = add_noise(self.view(), noise, seed=3, capture=0)
        c = add_noise(self.view(), noise, seed=3, capture=1)
        self.assertEqual(a["depth"], b["depth"])
        self.assertNotEqual(a["depth"], c["depth"])

    def test_noise_degrades_depth_and_segments(self):
        clean = self.view()
        noisy = add_noise(clean, {"depth_sigma_m": 0.003, "edge_dropout": 1.0, "segment_miss": 0.2}, 1, 0)
        depth = array.array("f")
        depth.frombytes(noisy["depth"])
        ids = array.array("I")
        ids.frombytes(noisy["segments"])
        self.assertTrue(any(z != z for z in depth))                      # holes on the block's edge
        self.assertLess(sum(1 for i in ids if i == 10), 400 * 0.9)       # missed object pixels
        self.assertNotEqual(noisy["depth"], clean["depth"])

    def test_a_noisy_camera_is_described_as_noisy(self):
        from rah.live.session import LiveSession
        noisy = LiveSession(load_rig("armature-panda-cameras-noisy"), load_task("stack-blocks"), Path(tempfile.mkdtemp()),
                            headless=True, speed=0, step_mode=False)
        clean = LiveSession(load_rig("armature-panda-cameras"), load_task("stack-blocks"), Path(tempfile.mkdtemp()),
                            headless=True, speed=0, step_mode=False)
        for session in (noisy, clean):
            session.rig = type("R", (), {"devices": {}})()
        self.assertIn("degraded", noisy.devices()["overhead"]["note"])
        self.assertIn("depth_sigma_m", noisy.devices()["overhead"]["noise"])
        self.assertIn("Ideal", clean.devices()["overhead"]["note"])

    def test_unknown_noise_setting_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "depth_sigma"):
            add_noise(self.view(), {"blur": 1}, 1, 0)


class StudioToleranceTests(unittest.TestCase):
    def test_tolerance_tighter_than_the_studio_is_refused_on_camera_rigs(self):
        from rah.live.session import LiveSession
        task = {**load_task("stack-blocks"), "tolerance": {"at_m": 0.01}}
        session = LiveSession(load_rig("armature-panda-cameras"), task, Path(tempfile.mkdtemp()), headless=True,
                              speed=0, step_mode=False)
        try:
            with self.assertRaisesRegex(BackendError, "18 mm"):
                session.start()
        finally:
            session.close()
        # A bench rig in batch mode never mirrors the studio, so it may use any tolerance.
        session = LiveSession(load_rig("armature-panda-bench"), task, Path(tempfile.mkdtemp()), headless=True,
                              speed=0, step_mode=False)
        try:
            session.start()
        finally:
            session.close()
