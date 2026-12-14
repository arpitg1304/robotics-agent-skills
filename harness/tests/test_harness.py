"""Harness tests. Backend tests need an ARMATURE checkout and are skipped without one.

Run from the harness directory: python3 -m unittest discover -s tests
"""

import contextlib
import io
import json
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

HARNESS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HARNESS))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "robot-env-protocol"))

from rah.backend import Backend, BackendError, _checkout_siblings, resolve_armature_home  # noqa: E402
from rah.cli import main as rah_main  # noqa: E402
from rah.rig import EpisodeOver, Rig, load_rig, load_task  # noqa: E402
from rah.replay import find_studio, make_server, pick_episode  # noqa: E402
from rah.runner import app_digest, format_summary, mark_early_return, run  # noqa: E402

try:
    resolve_armature_home()
    ARMATURE = True
except BackendError:
    ARMATURE = False

PACKAGE = HARNESS / "rah"
PANDA = PACKAGE / "rigs" / "armature-panda-bench.json"
EXAMPLE = HARNESS / "examples" / "pick_place" / "app.py"


class ManifestTests(unittest.TestCase):
    def test_shipped_manifests_load(self):
        for path in (PACKAGE / "rigs").glob("*.json"):
            rig = load_rig(path)
            self.assertEqual(rig["name"], path.stem)
        for path in (PACKAGE / "tasks").glob("*.json"):
            task = load_task(path)
            self.assertEqual(task["name"], path.stem)
            seeds = task["seeds"]
            self.assertFalse(set(seeds["dev"]) & set(seeds["held_out"]), "dev and held-out seeds overlap")

    def test_builtin_names_resolve(self):
        self.assertEqual(load_rig("armature-panda-bench")["robot"], "panda")
        self.assertEqual(load_task("stack-blocks.json")["name"], "stack-blocks")
        with self.assertRaisesRegex(BackendError, "armature-panda-bench"):
            load_rig("no-such-rig")

    def test_missing_field_is_reported(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rig.json"
            path.write_text(json.dumps({"name": "x"}))
            with self.assertRaisesRegex(BackendError, "backend, robot"):
                load_rig(path)

    def test_app_digest_tracks_source_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            app = Path(tmp) / "app.py"
            app.write_text("def run(rig): pass\n")
            before = app_digest(app)
            (Path(tmp) / "drivers.py").write_text("X = 1\n")
            self.assertNotEqual(before, app_digest(app))


class EarlyReturnTests(unittest.TestCase):
    def report(self, outcome="slipped", success=False, out_of_budget=False, holds=(True, True)):
        return {"outcome": outcome, "success": success, "out_of_budget": out_of_budget,
                "goal": [{"relation": f"at(object_{i},target_{i})", "holds": h} for i, h in enumerate(holds)]}

    def test_all_goals_holding_is_labelled_returned_early(self):
        report = self.report()
        mark_early_return(report)
        self.assertEqual(report["outcome"], "returned_early")
        self.assertEqual(report["evaluator_outcome"], "slipped")
        self.assertTrue(report["returned_early"])

    def test_unmet_goal_keeps_the_evaluator_outcome(self):
        report = self.report(holds=(True, False))
        mark_early_return(report)
        self.assertEqual(report["outcome"], "slipped")
        self.assertTrue(report["returned_early"])
        self.assertNotIn("evaluator_outcome", report)

    def test_finished_episodes_are_not_flagged(self):
        for report in (self.report(outcome="success", success=True), self.report(out_of_budget=True),
                       self.report(outcome="safety_violation"), self.report(outcome="fell")):
            outcome = report["outcome"]
            mark_early_return(report)
            self.assertEqual(report["outcome"], outcome)
            self.assertNotIn("returned_early", report)

    def test_summary_explains_the_success_rule(self):
        report = self.report()
        mark_early_return(report)
        report.update(seed=1, progress=1.0, steps=600, goal_error_m=[0.004, 0.003], last_mark="home",
                      beliefs={"wrong": 0, "max_position_error_m": 0.001}, events=[])
        text = format_summary({"episodes": [report], "succeeded": 0, "split": "dev", "mean_progress": 1.0,
                               "rig": "r", "task": "t", "app_digest": "x"})
        self.assertIn("every goal relation holding", text)
        self.assertIn("rig.done", text)


class CliTests(unittest.TestCase):
    def rah(self, *argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = rah_main(list(argv))
        return code, out.getvalue(), err.getvalue()

    def test_show_prints_builtin_manifests(self):
        code, out, _ = self.rah("show", "task", "stack-blocks")
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(out), load_task("stack-blocks"))
        code, out, _ = self.rah("show", "rig", str(PANDA))
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(out)["robot"], "panda")

    def test_show_unknown_name_lists_builtins(self):
        code, _, err = self.rah("show", "task", "no-such-task")
        self.assertEqual(code, 2)
        self.assertIn("stack-blocks", err)


class ArmatureLookupTests(unittest.TestCase):
    def test_siblings_only_from_a_source_checkout(self):
        with tempfile.TemporaryDirectory() as tmp:
            package = Path(tmp) / "repo" / "harness" / "rah"
            package.mkdir(parents=True)
            # Installed layout: no pyproject.toml beside the package, so nothing to look next to.
            self.assertEqual(_checkout_siblings(package), [])
            (package.parent / "pyproject.toml").write_text("")
            names = [p.name for p in _checkout_siblings(package)]
            self.assertEqual(names, ["armature", "ARMATURE"])
            self.assertTrue(all(p.parent == Path(tmp) for p in _checkout_siblings(package)))

    def test_configured_home_wins(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp) / "sim"
            (home / "src" / "simulation").mkdir(parents=True)
            (home / "src" / "simulation" / "environment.js").write_text("")
            self.assertEqual(resolve_armature_home(str(home)), home.resolve())


@unittest.skipUnless(ARMATURE, "ARMATURE checkout not found (set ARMATURE_HOME)")
class ArmatureBackendTests(unittest.TestCase):
    def setUp(self):
        self.manifest = load_rig(PANDA)
        self.backend = Backend(self.manifest["backend"])
        self.addCleanup(self.backend.close)
        self.rig = Rig(self.backend, self.manifest)
        self.task = load_task(PACKAGE / "tasks" / "transfer-blocks.json")

    def test_probe_describes_devices(self):
        self.assertEqual(set(self.rig.devices), {"arm", "gripper", "tracker"})
        self.assertEqual(len(self.rig.devices["arm"]["joints"]), 7)
        self.assertEqual(self.rig.devices["tracker"]["mount"]["xyz"], self.manifest["peripherals"]["tracker"]["mount"]["xyz"])

    def test_app_sees_no_evaluator_state(self):
        self.rig._begin(self.task, 1)
        self.assertNotIn("goal_error_m", json.dumps(self.rig.task))
        self.assertEqual(self.rig.claim("holding", id=None), None)
        self.assertEqual(set(self.rig.step()), {"step", "stamp", "done"})

    def test_matched_manifest_is_only_in_full_report(self):
        from rah.runner import blind_report

        self.rig._begin(load_task("stack-matched"), 6)
        self.assertNotIn("objectMasses", json.dumps(self.rig.task))
        report = self.rig._finish()["report"]
        self.assertEqual(len(report["resolved_scene"]["objectMasses"]), 3)
        self.assertNotIn("resolved_scene", blind_report(dict(report, seed=6)))
        self.rig._begin(self.task, 6)
        self.assertNotIn("resolved_scene", self.rig._finish()["report"])

    def test_tracker_is_rate_limited_and_in_its_own_frame(self):
        self.rig._begin(self.task, 1)
        first = self.rig.read("tracker")
        self.rig.step()
        self.assertEqual(self.rig.read("tracker")["stamp"], first["stamp"])
        self.rig.step()
        self.assertGreater(self.rig.read("tracker")["stamp"], first["stamp"])
        # Blocks rest on the bench at y ~ 0.02 in the world; the mounted tracker must not report that.
        self.assertGreater(abs(first["objects"][0]["position"][1] - 0.02), 0.05)

    def test_same_seed_reproduces(self):
        samples = []
        for _ in range(2):
            self.rig._begin(self.task, 7)
            self.rig.step(5)
            samples.append(self.rig.read("tracker"))
            self.rig._finish()
        self.assertEqual(samples[0], samples[1])

    def test_invalid_command_is_rejected(self):
        self.rig._begin(self.task, 1)
        with self.assertRaisesRegex(BackendError, "7 finite numbers"):
            self.rig.write("arm", position=[0.0])

    def test_leaving_workspace_ends_episode(self):
        self.rig._begin(self.task, 1)
        below_bench = self.rig.call("arm", "ik", position=[0.1, -0.05, 0.0])["position"]
        self.rig.write("arm", position=below_bench)
        with self.assertRaises(EpisodeOver):
            for _ in range(300):
                self.rig.step()
        report = self.rig._finish()["report"]
        self.assertEqual(report["outcome"], "safety_violation")
        self.assertEqual(report["safety_violation"]["axis"], "y")

    def test_wrong_belief_is_scored(self):
        self.rig._begin(self.task, 1)
        self.rig.claim("object_position", id=0, position=[1.0, 1.0, 1.0])
        self.rig.claim("holding", id=0)
        beliefs = self.rig._finish()["report"]["beliefs"]
        self.assertEqual(beliefs["wrong"], 1)
        self.assertGreater(beliefs["max_position_error_m"], 0.5)

    def test_backend_conforms_to_the_protocol(self):
        from robot_env_protocol.conformance import run as run_conformance
        results = {r.check: (r.status, r.detail) for r in run_conformance(self.manifest)}
        self.assertNotIn("FAIL", [status for status, _ in results.values()], results)

    def test_unknown_goal_is_rejected(self):
        task = {**self.task, "goal": [{"rel": "at", "a": "object_9", "b": "target_0"}]}
        with self.assertRaisesRegex(BackendError, "object_9"):
            self.rig._begin(task, 1)

    def spawned(self, task, seed):
        """Where the parts start and the physics used, from the tracker and the mirror config."""
        self.rig._begin(task, seed)
        config = self.backend.request("mirror")["config"]
        world = [o["position"] for o in self.rig.read("tracker")["objects"]]
        self.rig._finish()
        return config, world

    def test_scattered_layout_is_per_seed_and_clear_of_targets(self):
        task = load_task("transfer-scattered")
        first, _ = self.spawned(task, 3)
        again, _ = self.spawned(task, 3)
        other, _ = self.spawned(task, 4)
        self.assertEqual(first["spawnPositions"], again["spawnPositions"])
        self.assertEqual(first["friction"], again["friction"])
        self.assertNotEqual(first["spawnPositions"], other["spawnPositions"])
        lo, hi = task["scene"]["vary"]["friction"]
        self.assertTrue(lo <= first["friction"] <= hi)
        self.rig._begin(task, 3)
        targets = [t["position"] for t in self.rig.task["layout"]["targets"]]
        self.rig._finish()
        for x, _, z in first["spawnPositions"]:
            for t in targets:
                self.assertGreaterEqual(((x - t[0]) ** 2 + (z - t[2]) ** 2) ** 0.5, 0.04)

    def test_cluster_puts_each_part_next_to_another(self):
        task = load_task("transfer-cluster")
        lo, hi = task["scene"]["spawn"]["gap_m"]
        for seed in (1, 2, 3):
            config, _ = self.spawned(task, seed)
            parts = config["spawnPositions"]
            for i, (x, _, z) in enumerate(parts):
                # Blocks are 40 mm wide: the nearest neighbour's edge is within the gap range.
                gaps = [max(abs(x - q[0]), abs(z - q[2])) - 0.04 for k, q in enumerate(parts) if k != i]
                self.assertLess(min(gaps), hi + 0.01)
                self.assertGreater(min(gaps), lo - 0.001)

    def test_task_tolerance_is_published_and_judged(self):
        task = {**self.task, "tolerance": {"at_m": 0.001}}
        self.rig._begin(task, 1)
        self.assertEqual(self.rig.task["layout"]["tolerance"]["at_m"], 0.001)
        self.rig._finish()
        with self.assertRaisesRegex(BackendError, "at_m must be positive"):
            self.rig._begin({**self.task, "tolerance": {"at_m": 0}}, 1)

    def test_unknown_scene_extension_is_rejected(self):
        scene = {**self.task["scene"], "vary": {"gravity": [1, 2]}}
        with self.assertRaisesRegex(BackendError, "vary.gravity"):
            self.rig._begin({**self.task, "scene": scene}, 1)
        scene = {**self.task["scene"], "spawn": {"kind": "scatter", "region": {"so101": {"x": [0, 1], "z": [0, 1]}}}}
        with self.assertRaisesRegex(BackendError, "no entry for robot 'panda'"):
            self.rig._begin({**self.task, "scene": scene}, 1)


@unittest.skipUnless(ARMATURE, "ARMATURE checkout not found (set ARMATURE_HOME)")
class EndToEndTests(unittest.TestCase):
    def run_app(self, app: Path, task_name: str, seeds):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "runs" / "one"
            task = load_task(PACKAGE / "tasks" / f"{task_name}.json")
            summary = run(load_rig(PANDA), task, str(app), seeds, out, timeout_s=120, note="test")
            ledger = [json.loads(line) for line in (out.parent / "ledger.jsonl").read_text().splitlines()]
            self.assertTrue((out / f"episode-{seeds[0]}.trace.jsonl").stat().st_size)
        self.assertEqual(ledger[-1]["app_digest"], summary["app_digest"])
        return summary

    def test_reference_app_solves_custom_goal_task(self):
        summary = self.run_app(EXAMPLE, "transfer-crossed", [1])
        episode = summary["episodes"][0]
        self.assertTrue(episode["success"], episode)
        self.assertEqual(episode["beliefs"]["wrong"], 0)
        self.assertLess(episode["beliefs"]["max_position_error_m"], 0.005)

    def test_replay_is_recorded_and_served(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "runs" / "one"
            app = Path(tmp) / "app.py"
            app.write_text("def run(rig):\n    rig.mark('wait')\n    rig.step(4)\n")
            task = load_task(PACKAGE / "tasks" / "transfer-blocks.json")
            run(load_rig(PANDA), task, str(app), [2, 1], out, timeout_s=60)
            # Both episodes fail, so the first failed one in run order is picked.
            chosen = pick_episode(out, None)
            self.assertEqual(chosen.name, "episode-2.replay.json")
            self.assertEqual(pick_episode(out, 1).name, "episode-1.replay.json")
            with self.assertRaisesRegex(BackendError, "seed 9"):
                pick_episode(out, 9)
            replay = json.loads(chosen.read_text())
            self.assertEqual(len(replay["actions"]), 4)
            self.assertEqual(len(replay["actions"][0]), 8)
            self.assertEqual(replay["marks"], [[0, "start"], [0, "wait"]])
            self.assertEqual(replay["config"]["seed"], 2)

            studio = Path(tmp) / "studio.html"
            studio.write_text("<html>studio</html>")
            server = make_server(chosen, studio)
            self.addCleanup(server.server_close)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            self.addCleanup(server.shutdown)
            base = f"http://127.0.0.1:{server.server_address[1]}"
            with urllib.request.urlopen(base + "/") as response:
                self.assertIn(b"rah replay", response.read())
            with urllib.request.urlopen(base + "/replay.json") as response:
                self.assertEqual(json.loads(response.read())["seed"], 2)
            with self.assertRaises(urllib.error.HTTPError) as refused:
                urllib.request.urlopen(base + "/../rah/cli.py")
            refused.exception.close()

    def test_app_crash_is_an_outcome_not_a_harness_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            app = Path(tmp) / "app.py"
            app.write_text("def run(rig):\n    rig.step(3)\n    raise ValueError('boom')\n")
            episode = self.run_app(app, "transfer-blocks", [1])["episodes"][0]
        self.assertEqual(episode["outcome"], "app_error")
        self.assertIn("boom", episode["app_error"])
        self.assertFalse(episode["success"])


if __name__ == "__main__":
    unittest.main()


try:
    from rah.backend import resolve_mujoco  # noqa: E402

    resolve_mujoco({})
    MUJOCO = True
except BackendError:
    MUJOCO = False


@unittest.skipUnless(MUJOCO, "MuJoCo backend not installed (rah setup mujoco)")
class MujocoBackendTests(unittest.TestCase):
    def setUp(self):
        self.manifest = load_rig("mujoco-panda-bench")
        self.backend = Backend(self.manifest["backend"])
        self.addCleanup(self.backend.close)
        self.rig = Rig(self.backend, self.manifest)

    def test_speaks_the_same_device_interface(self):
        self.assertEqual(set(self.rig.devices), {"arm", "gripper", "tracker"})
        self.assertEqual(len(self.rig.devices["arm"]["joints"]), 7)
        self.rig._begin(load_task("transfer-blocks"), 1)
        self.assertEqual([round(v, 3) for v in self.rig.read("arm")["tcp"]], self.rig.task["layout"]["home_tcp"])
        self.assertAlmostEqual(self.rig.read("gripper")["position"], self.rig.devices["gripper"]["open"], places=3)

    def test_world_is_y_up_and_the_tracker_mount_matches_the_policy_library(self):
        from rah.policy import mount_to_world
        self.rig._begin(load_task("transfer-blocks"), 1)
        sample = self.rig.read("tracker")["objects"][0]["position"]
        world = mount_to_world(self.rig.devices["tracker"]["mount"], sample)
        self.assertAlmostEqual(world[1], 0.02, delta=0.003)  # a 40 mm block resting on the bench
        self.assertAlmostEqual(world[0], 0.02, delta=0.03)   # in the spawn row

    def test_ik_reaches_with_the_tool_down(self):
        self.rig._begin(load_task("transfer-blocks"), 1)
        solution = self.rig.call("arm", "ik", position=[0.1, 0.1, 0.1])
        self.assertLess(solution["residual"], 1e-3)
        self.assertLess(max(abs(a - b) for a, b in zip(self.rig.call("arm", "fk", position=solution["position"])["tcp"],
                                                         [0.1, 0.1, 0.1])), 1e-3)

    def test_same_seed_reproduces(self):
        samples = []
        for _ in range(2):
            self.rig._begin(load_task("stack-blocks"), 4)
            q = self.rig.call("arm", "ik", position=[0.05, 0.15, 0.0])["position"]
            self.rig.write("arm", position=q)
            self.rig.step(20)
            samples.append((self.rig.read("arm"), self.rig.read("tracker")))
            self.rig._finish()
        self.assertEqual(samples[0], samples[1])

    def test_unsupported_scene_is_refused(self):
        task = load_task("transfer-blocks")
        with self.assertRaisesRegex(BackendError, "supports objects"):
            self.rig._begin({**task, "scene": {**task["scene"], "object": "cans"}}, 1)

    def test_generated_scenes_match_the_armature_layouts(self):
        """Scenes are expanded by the harness, so a seed gives the same layout on every backend."""
        self.rig._begin(load_task("transfer-cluster"), 1)
        config = self.rig._finish()["trace"][0]["objects"]
        # Seed 1 of transfer-cluster, as the ARMATURE bridge generated it before generation moved to rah.
        expected = [[0.089, -0.176], [0.094, -0.124], [0.085, -0.225]]
        self.assertEqual([[round(p[0], 3), round(p[2], 3)] for p in config], expected)

    def test_reference_policy_solves_a_task(self):
        from rah.live.session import run_policy
        with tempfile.TemporaryDirectory() as tmp:
            summary = run_policy(self.manifest, load_task("stack-blocks"),
                                 str(HARNESS / "examples" / "tracker_pick_place" / "policy.py"), [1, 2],
                                 Path(tmp) / "runs" / "r", headless=True, speed=0, step_mode=False, timeout_s=120,
                                 split="dev", note="", keep_open=False, jobs=2)
        self.assertEqual(summary["succeeded"], 2)


@unittest.skipUnless(MUJOCO, "MuJoCo backend not installed (rah setup mujoco)")
class MujocoCameraTests(unittest.TestCase):
    def setUp(self):
        self.manifest = load_rig("mujoco-panda-cameras")
        self.backend = Backend(self.manifest["backend"])
        self.addCleanup(self.backend.close)
        self.rig = Rig(self.backend, self.manifest)

    def test_backend_declares_capture(self):
        self.assertTrue(self.backend.info["capabilities"]["capture"])
        self.assertFalse(self.backend.info["capabilities"]["mirror"])

    def test_capture_is_calibrated(self):
        """A part's true centre projects onto that part's pixels, and depth there matches geometry."""
        import array
        import base64
        from rah.policy import View
        self.rig._begin(load_task("transfer-blocks"), 2)
        park = self.rig.call("arm", "ik", position=[-0.2, 0.45, 0.0])["position"]  # out of the camera's view
        self.rig.write("arm", position=park)
        self.rig.step(60)
        raw = self.backend.request("capture", camera="overhead")
        depth, segments = array.array("f"), array.array("I")
        depth.frombytes(base64.b64decode(raw["depth"]))
        segments.frombytes(base64.b64decode(raw["segments"]))
        view = View(raw["camera"], raw["width"], raw["height"], raw["K"], raw["world_from_optical"], raw["step"],
                    depth, segments, base64.b64decode(raw["rgb_png"]))
        self.rig._finish()
        self.rig._begin(load_task("transfer-blocks"), 2)  # same seed: the parts are where they were
        truth = [o["position"] for o in self._world_objects()]
        for i, centre in enumerate(truth):
            top = [centre[0], centre[1] + 0.02, centre[2]]
            u, v = view.world_to_pixel(top)
            index = int(v) * view.width + int(u)
            self.assertEqual(view.segments[index], 10 + i)
            back = view.pixel_to_world(u, v, view.depth[index])
            self.assertLess(max(abs(a - b) for a, b in zip(back, top)), 0.002)

    def _world_objects(self):
        # The camera rig has no tracker; read ground truth from the evaluator's trace instead.
        trace = self.rig._finish()["trace"]
        return [{"position": p} for p in trace[0]["objects"]]

    def test_camera_policy_runs_through_backend_capture(self):
        from rah.live.session import run_policy
        with tempfile.TemporaryDirectory() as tmp:
            summary = run_policy(self.manifest, load_task("stack-blocks"),
                                 str(HARNESS / "examples" / "camera_stack" / "policy.py"), [1, 2],
                                 Path(tmp) / "runs" / "r", headless=True, speed=0, step_mode=False, timeout_s=120,
                                 split="dev", note="", keep_open=False, jobs=2)
        self.assertEqual(summary["succeeded"], 2)
        for episode in summary["episodes"]:
            self.assertLess(episode["beliefs"]["max_position_error_m"], 0.003)

    def test_keyframes_fall_back_to_a_camera_the_rig_has(self):
        """A rig without an 'overhead' camera still records keyframes, and never fails a step over one."""
        from rah.live.session import run_policy
        rig = json.loads(json.dumps(self.manifest))
        rig["peripherals"]["cameras"]["names"] = ["wrist"]
        with tempfile.TemporaryDirectory() as tmp:
            program = Path(tmp) / "policy.py"
            program.write_text("from rah import policy as p\n"
                               "def main(ctx):\n"
                               "    with p.step('look') as s:\n"
                               "        s.require('a view', p.look('wrist').width == 640)\n"
                               "p.run(main)\n")
            summary = run_policy(rig, load_task("stack-blocks"), str(program), [1], Path(tmp) / "runs" / "r",
                                 headless=True, speed=0, step_mode=False, timeout_s=60, split="dev", note="",
                                 keep_open=False, keyframes=True)
            episode = summary["episodes"][0]
            self.assertEqual(episode["first_failed_step"], None)
            self.assertTrue(list((Path(tmp) / "runs" / "r" / "episode-1" / "keyframes").glob("*.png")))

    def test_watching_is_refused_without_a_studio(self):
        from unittest.mock import patch
        from rah.live.session import LiveSession
        with tempfile.TemporaryDirectory() as tmp, patch("rah.live.session.resolve_armature_home", return_value=Path(tmp)):
            session = LiveSession(self.manifest, load_task("stack-blocks"), Path(tmp), headless=False,
                                  speed=1, step_mode=False)
            try:
                with self.assertRaisesRegex(BackendError, "setup armature"):
                    session.start()
            finally:
                session.close()

    @unittest.skipUnless(ARMATURE, "ARMATURE checkout required to render native frames")
    def test_native_camera_run_exports_studio_frames(self):
        from rah.live.session import LiveSession
        with tempfile.TemporaryDirectory() as tmp:
            task = {**load_task("stack-blocks"), "tolerance": {"at_m": 0.01}}
            session = LiveSession(self.manifest, task, Path(tmp), headless=True, speed=0, step_mode=False, frames=2)
            try:
                url = session.start()
                with self.assertRaises(urllib.error.HTTPError) as denied:
                    urllib.request.urlopen(url + "api/browser/next?timeout=0")
                denied.exception.close()
                self.assertEqual(denied.exception.code, 403)
                session.rig._begin(task, 1)
                state = session.backend.request("frame")
                session.channel.request("native", stream=1, states=[state], speed=0)
                session.episode = {"dir": Path(tmp), "seed": 1}
                session._stream = 1
                session._advance(34)
                session._flush()
                self.assertEqual(session.episode["timing"]["native_calls"], 2)
                self.assertEqual(session.episode["timing"]["mirrored_ticks"], 34)
                self.assertEqual(session._capture("overhead")["width"], 640)
                for step in (2, 4, 30, 34):
                    data = (Path(tmp) / "frames" / f"{step:06d}.jpg").read_bytes()
                    self.assertTrue(data.startswith(bytes.fromhex("ffd8")))
            finally:
                session.close()


class NativeChannelTests(unittest.TestCase):
    def test_resume_redelivers_only_unacknowledged_states(self):
        from concurrent.futures import ThreadPoolExecutor
        from rah.live.session import BrowserChannel
        channel = BrowserChannel()
        with ThreadPoolExecutor(1) as pool:
            for step in (0, 12):
                result = pool.submit(channel.request, "native", timeout=5, stream=1, states=[{"step": step}])
                command = channel.next_command(2)
                boot = channel.next_command(0, reconnect=True)
                if step:
                    self.assertTrue(boot["resume"])
                    self.assertEqual(boot["states"][0]["step"], 0)
                    boot = channel.next_command(0)
                self.assertEqual(boot, command)
                for _ in range(2):
                    channel.deliver({"id": command["id"], "ok": True, "result": step})
                self.assertEqual(result.result(), step)
                self.assertIsNone(channel.next_command(0))
            self.assertEqual(channel.next_command(0, reconnect=True)["states"], [{"step": 12}])


@unittest.skipUnless(MUJOCO, "MuJoCo backend not installed (rah setup mujoco)")
class MujocoSo101Tests(unittest.TestCase):
    def setUp(self):
        self.manifest = load_rig("mujoco-so101-bench")
        self.backend = Backend(self.manifest["backend"])
        self.addCleanup(self.backend.close)
        self.rig = Rig(self.backend, self.manifest)

    def test_five_joints_and_a_revolute_jaw(self):
        self.assertEqual(len(self.rig.devices["arm"]["joints"]), 5)
        gripper = self.rig.devices["gripper"]
        self.assertEqual((gripper["type"], gripper["unit"]), ("revolute_jaw", "rad"))
        self.rig._begin(load_task("transfer-blocks"), 1)
        layout = self.rig.task["layout"]
        self.assertAlmostEqual(layout["parts"][0]["height_m"], 0.026)  # the compact bench's scaled blocks
        self.assertEqual([round(v, 3) for v in self.rig.read("arm")["tcp"]], layout["home_tcp"])
        self.assertAlmostEqual(self.rig.read("gripper")["position"], gripper["open"], places=2)

    def test_ik_reaches_the_stack_with_the_tool_down(self):
        self.rig._begin(load_task("stack-blocks"), 1)
        top = self.rig.task["layout"]["targets"][2]["position"]
        solution = self.rig.call("arm", "ik", position=top)
        self.assertLess(solution["residual"], 1e-3)
        self.rig.write("arm", position=solution["position"])
        self.rig.step(60)
        self.assertLess(max(abs(a - b) for a, b in zip(self.rig.read("arm")["tcp"], top)), 0.003)

    def test_jaw_closes_on_a_part(self):
        self.rig._begin(load_task("transfer-blocks"), 1)
        from rah.policy import mount_to_world
        tracker = self.rig.devices["tracker"]
        part = mount_to_world(tracker["mount"], self.rig.read("tracker")["objects"][0]["position"])
        for target in ([part[0], 0.06, part[2]], part):
            self.rig.write("arm", position=self.rig.call("arm", "ik", position=target)["position"])
            self.rig.step(45)
        self.rig.write("gripper", position=self.rig.devices["gripper"]["closed"])
        self.rig.step(45)
        self.assertTrue(self.rig.read("gripper")["object_detected"])
        self.rig.write("arm", position=self.rig.call("arm", "ik", position=[part[0], 0.065, part[2]])["position"])
        self.rig.step(45)
        lifted = mount_to_world(tracker["mount"], self.rig.read("tracker")["objects"][0]["position"])
        self.assertGreater(lifted[1], part[1] + 0.03)  # the jaw carried the part up with it


