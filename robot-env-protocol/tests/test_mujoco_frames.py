"""Privileged MuJoCo snapshots and MJB handoff through the real JSON-lines backend."""

import base64
import hashlib
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot_env_protocol import Backend, BackendError
from robot_env_protocol.adapters import resolve_mujoco
from robot_env_protocol.schema import errors, load

SPEC = {"type": "mujoco"}
CAMERAS = {"cameras": {"names": ["overhead", "wrist"], "width": 800, "height": 600}}


def direction_z(quaternion):
    """Direction of the local positive Z axis in world coordinates."""
    x, y, z, w = quaternion
    return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]


class NativeFrames(unittest.TestCase):
    def setUp(self):
        try:
            resolve_mujoco(SPEC)
        except BackendError as exc:
            self.skipTest(str(exc))
        self.backend = Backend(SPEC)
        self.addCleanup(self.backend.close)
        self.request = self.backend.request

    def test_inspection_does_not_add_policy_cameras(self):
        for robot in ("panda", "so101"):
            rig = {"robot": robot}
            original = self.request("configure", rig=rig)
            self.assertEqual(self.request("configure", rig=rig, inspectorCameras=True), original)
            self.request("reset", seed=6)
            frame = self.request("step", n=2, frames=True)["frames"][-1]
            self.assertEqual({c["name"] for c in frame["cameras"]}, {"wrist", "overhead"})
            self.assertTrue(all(c["inspectorOnly"] for c in frame["cameras"]))
            self.assertAlmostEqual(frame["stamp"] - frame["contactStamp"], 1/480)
            self.assertTrue(frame["contacts"])
            for c in frame["contacts"]:
                self.assertEqual(len(c["point"]), 3)
                self.assertAlmostEqual(math.hypot(*c["normal"]), 1)
                self.assertAlmostEqual(sum(x*y for x, y in zip(c["normal"], c["forceN"])), c["normalN"])
                if c["a"] == "world":
                    self.assertGreater(c["normal"][1], 0.99)
            with self.assertRaisesRegex(BackendError, "No camera"):
                self.request("capture", camera="overhead")

    def test_world_frames_and_completed_ticks(self):
        self.assertEqual(errors(self.backend.info, load("hello")), [])
        self.assertEqual(self.backend.capabilities["stateFrames"], 1)
        self.assertFalse(self.backend.capabilities["mirror"])
        for robot, count, width, jaw in [("panda", 7, 0.04, "m"), ("so101", 5, 0.026, "rad")]:
            with self.subTest(robot=robot):
                self.request("configure", rig={"robot": robot, "peripherals": CAMERAS})
                with self.assertRaisesRegex(BackendError, "reset"):
                    self.request("frame")
                reset = self.request("reset", scene={"task": "stack", "maxSteps": 4})
                self.assertNotIn("frames", reset)
                first = self.request("frame")
                self.assertEqual(first["step"], 0)
                self.assertEqual(first["stamp"], 0)
                self.assertEqual(first["goals"], [t["position"] for t in reset["layout"]["targets"]])
                self.assertEqual(first["units"]["gripper"], jaw)
                self.assertEqual(first["task"], "stack")
                self.assertEqual(first["up"], "+Y")
                self.assertRegex(first["modelHash"], "^[a-f0-9]{64}$")
                self.assertEqual([f["name"] for f in first["fixtures"]], ["bench", "target_0"])
                self.assertEqual(first["fixtures"][0]["position"], [0, 0, 0])
                part = first["objects"][0]
                self.assertAlmostEqual(part["size"][1], width)
                self.assertAlmostEqual(part["position"][1], width / 2, delta=0.001)
                self.assertLess(part["position"][2], 0)
                self.assertLess(math.dist(direction_z(part["quaternion"]), [0, 0, 1]), 1e-6)
                self.assertLess(math.dist(direction_z(first["links"][0]["quaternion"]), [0, 1, 0]), 1e-6)
                overhead, wrist = first["cameras"]
                self.assertLess(math.dist(direction_z(overhead["quaternion"]), [0, 1, 0]), 1e-6)
                self.assertGreater(overhead["position"][1], 0.5)
                self.assertEqual((overhead["width"], overhead["height"]), (800, 600))
                self.assertTrue(first["contacts"])
                self.assertTrue(all(c["normalN"] >= 0 for c in first["contacts"]))
                with self.assertRaisesRegex(BackendError, "boolean"):
                    self.request("step", frames="false")
                target = first["q"][:]
                target[0] += 0.3
                self.request("write", device="arm", command={"position": target})
                result = self.request("step", n=7, frames=True)
                self.assertTrue(result["done"])
                self.assertEqual([f["step"] for f in result["frames"]], [1, 2, 3, 4])
                last = result["frames"][-1]
                self.assertEqual(last, self.request("frame"))
                self.assertEqual(last["stamp"], 4 / reset["control_hz"])
                self.assertEqual(last["modelHash"], first["modelHash"])
                self.assertEqual(last["cameras"][0], overhead)
                self.assertNotEqual(last["cameras"][1]["position"], wrist["position"])
                self.assertEqual(last["q"], self.request("read", device="arm")["position"])
                fk = self.request("call", device="arm", method="fk", params={"position": last["q"]})
                self.assertLess(math.dist(last["tcp"], fk["tcp"]), 1e-10)
                for key in ("q", "torques", "velocity"):
                    self.assertEqual(len(last[key]), count)
                for key in ("links", "objects", "fixtures", "cameras"):
                    for pose in last[key]:
                        self.assertAlmostEqual(math.hypot(*pose["quaternion"]), 1)
                self.request("finish")
                with self.assertRaisesRegex(BackendError, "reset"):
                    self.request("model")

    def test_recording_does_not_change_rollout_or_devices(self):
        rig = {"robot": "panda", "peripherals": {"tracker": {"rate_hz": 10, "noise_m": 0.001}}}
        self.request("configure", rig=rig)

        def rollout(watch):
            self.request("reset", seed=12, scene={"randomize": True})
            q = self.request("read", device="arm")["position"]
            q[1] -= 0.12
            self.request("write", device="arm", command={"position": q})
            result = self.request("step", n=15, **({"frames": True} if watch else {}))
            self.assertEqual("frames" in result, watch)
            if watch:
                self.assertEqual(result["frames"][-1]["cameras"], [])
                self.assertEqual(result["frames"][-1], self.request("frame"))
            tracker = self.request("read", device="tracker")
            return tracker, self.request("finish")

        self.assertEqual(rollout(False), rollout(True))

    def test_compiled_scene_hash_and_handoff(self):
        self.assertEqual(self.backend.capabilities["binaryModel"], 1)
        self.request("configure", rig={"robot": "panda", "peripherals": CAMERAS})
        self.request("reset")
        initial = self.request("frame")
        self.request("step", n=2)
        model = self.request("model")
        binary = base64.b64decode(model.pop("mjb"), validate=True)
        self.assertEqual(model["modelHash"], hashlib.sha256(binary).hexdigest())
        self.assertEqual(model["modelHash"], initial["modelHash"])
        self.assertEqual(model["frame"], self.request("frame"))
        self.assertEqual(model["step"], 2)
        self.assertEqual(model["mujocoVersion"], self.backend.info["version"])
        self.assertEqual(len(model["limits"]), len(model["actuatorIds"]))
        self.assertEqual(set(model["linkBodyIds"]), {link["name"] for link in initial["links"]})
        self.assertTrue(all(map(math.isfinite, model["state"])))
        self.request("reset")
        self.assertEqual(self.request("frame"), initial)
        self.request("reset", scene={"mass": 0.2})
        self.assertNotEqual(self.request("frame")["modelHash"], model["modelHash"])
