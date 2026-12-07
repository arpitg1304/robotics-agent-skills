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

    def test_unknown_goal_is_rejected(self):
        task = {**self.task, "goal": [{"rel": "at", "a": "object_9", "b": "target_0"}]}
        with self.assertRaisesRegex(BackendError, "object_9"):
            self.rig._begin(task, 1)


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
