"""Matched scene generation and optional cross-engine reset checks."""

import json
import sys
import unittest
from contextlib import ExitStack
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot_env_protocol import Backend, BackendError, SceneError, expand_scene
from robot_env_protocol.adapters import backend_command
from robot_env_protocol.scenes import scene_digest

# 30 / 12 = 2.5 tests that both backends use the same sample rounding.
TRACKER = {"rate_hz": 12, "noise_m": 0.001}
SCENE = {"matched": True, "randomize": True, "vary": {"mass": [0.04, 0.12], "friction": [0.5, 1.0]}}


def resolve(scene=SCENE, seed=1, robot="panda"):
    def unexpected_layout(_):
        raise AssertionError("Matched tasks must be independent of the backend.")

    return expand_scene(scene, seed, robot, unexpected_layout, tracker=TRACKER)


class MatchedScenes(unittest.TestCase):
    def test_seeded_resolution(self):
        for robot in ("panda", "so101"):
            for task in ("transfer", "stack"):
                digests = set()
                for seed in range(100):
                    config = resolve({**SCENE, "task": task}, seed, robot)
                    reverse = dict(reversed(list(SCENE["vary"].items())))
                    self.assertEqual(config, resolve({**SCENE, "task": task, "vary": reverse}, seed, robot))
                    self.assertFalse(config["randomize"])
                    self.assertEqual(len(set(config["objectMasses"])), 3)
                    header = config["matched"]
                    self.assertEqual(header["version"], 1)
                    self.assertEqual(header["sha256"], scene_digest(json.loads(json.dumps(config))))
                    digests.add(header["sha256"])
                self.assertEqual(len(digests), 100)

    def test_independent_streams_and_overrides(self):
        scatter = {"kind": "scatter", "region": {"panda": {"x": [-0.1, 0.16], "z": [-0.26, 0.26]}}}
        a, b = resolve(), resolve({**SCENE, "spawn": scatter})
        self.assertNotEqual(a["spawnPositions"], b["spawnPositions"])
        for key in ("objectMasses", "friction", "padFriction"):
            self.assertEqual(a[key], b[key])
        self.assertEqual(a["matched"]["trackerSeed"], b["matched"]["trackerSeed"])
        explicit = {"objectMasses": [0.1, 0.05, 0.09], "spawnPositions": b["spawnPositions"],
                    "goalPositions": a["goalPositions"]}
        config = resolve({**SCENE, **explicit})
        for key, value in explicit.items():
            self.assertEqual(config[key], value)

    def test_reject_unsupported_inputs(self):
        for bad in ({"object": "tiles"}, {"objectCount": 0}, {"task": "kit"}, {"mass": -1, "vary": {}},
                    {"objectMasses": [0.1, 0.2]}, {"friction": -1, "vary": {}}, {"goalPositions": [[1, 2]]},
                    {"physicsMode": "dynamic"}, {"matched": 1}):
            with self.subTest(bad=bad), self.assertRaises(SceneError):
                resolve({**SCENE, **bad})
        with self.assertRaises(SceneError):
            resolve(robot="ur5e")

    def test_backends_apply_the_same_inputs(self):
        specs = [{"type": engine} for engine in ("armature", "mujoco")]
        try:
            for spec in specs:
                backend_command(spec)
        except BackendError as exc:
            self.skipTest(str(exc))
        with ExitStack() as stack:
            backends = [stack.enter_context(Backend(spec)) for spec in specs]
            if "matched" not in backends[0].capabilities["scene"]:
                self.skipTest("Update the local ARMATURE checkout to test matched scenes.")
            for robot in ("panda", "so101"):
                for backend in backends:
                    backend.request("configure", rig={"robot": robot, "peripherals": {"tracker": TRACKER}})
                for seed in (range(1, 51) if robot == "panda" else range(51, 101)):
                    task = "stack" if seed % 2 else "transfer"
                    scene = resolve({**SCENE, "task": task}, seed, robot)
                    noises = []
                    for backend in backends:
                        # Both adapters also verify body mass in the constructed physics model.
                        layout = backend.request("reset", seed=seed, scene=scene)["layout"]
                        self.assertEqual([g["position"] for g in layout["targets"]], scene["goalPositions"])
                        first = backend.request("read", device="tracker")
                        backend.request("step", n=2)
                        self.assertEqual(backend.request("read", device="tracker"), first)
                        backend.request("step", n=1)
                        second = backend.request("read", device="tracker")
                        self.assertEqual(second["stamp"], 0.1)
                        trace = backend.request("finish")["trace"]
                        for actual, requested in zip(trace[0]["objects"], scene["spawnPositions"]):
                            # Settled height and contact response are engine-dependent.
                            for axis in (0, 2):
                                self.assertAlmostEqual(actual[axis], requested[axis], delta=1e-5)
                        noises.append([x - y for sample, row in zip((first, second), trace)
                                       for obj, truth in zip(sample["objects"], row["objects"])
                                       for x, y in zip(obj["position"], truth)])
                    self.assertEqual(len(noises[0]), 18)
                    self.assertTrue(any(noises[0]))
                    for a, b in zip(*noises):
                        self.assertAlmostEqual(a, b, delta=1e-14)
                for backend in backends:
                    with self.assertRaisesRegex(BackendError, "digest"):
                        backend.request("reset", seed=seed, scene={**scene, "friction": 0.01})
                    with self.assertRaisesRegex(BackendError, "rig and seed"):
                        backend.request("reset", seed=seed + 1, scene=scene)
