"""MuJoCo backend for the robotics agent harness.

Speaks the harness backend protocol (one JSON request per line on stdin, one JSON response per
line on stdout), like the ARMATURE bridge, so rigs, tasks and programs carry over. Robot models
come from a local MuJoCo Menagerie checkout; nothing from it is copied into this repository.

The world frame the protocol uses is the harness convention: right-handed, +Y up, metres, bench
top at y = 0. MuJoCo is +Z up; conversion happens only at this boundary.

Usage: python bridge.py <path-to-mujoco_menagerie>
"""

from __future__ import annotations

import base64
import hashlib
import json
import math
import random
import struct
import sys
import zlib
from pathlib import Path

import mujoco
import numpy as np

# This adapter runs by file path, in a separate interpreter without a protocol install.
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from robot_env_protocol.scenes import mulberry32  # noqa: E402


def tracker_noise(seed, matched):
    if not matched:
        random_draw = random.Random(seed * 7919 + 17).gauss
        return lambda: random_draw(0, 1)
    # Same two draws and Box-Muller branch as the ARMATURE adapter.
    uniform = mulberry32(matched["trackerSeed"])

    def gaussian():
        return math.sqrt(-2 * math.log(max(uniform(), 1e-12))) * math.cos(2 * math.pi * uniform())

    return gaussian


PROTOCOL = 1
CONTROL_HZ = 30
SUBSTEPS = 16  # physics steps per control tick: timestep 1/480 s
TRACE_STRIDE = 3

AT_TOLERANCE_M = 0.018
ON_VERTICAL_M = 0.008
STILL_SPEED = 0.035
STABLE_STEPS = 15
LIFT_MARGIN_M = 0.01
MAX_EVENTS = 300
OPEN_FRACTION = 0.85  # the jaw counts as open above this fraction of its full opening

# Contact stiffness for parts and fingertip pads. MuJoCo's default (a 20 ms time constant) lets a
# gripped part sink a couple of millimetres into the pads and rock and creep a centimetre in a fast
# carry; 5 ms (above the 2-timestep stability floor) keeps it within about 2 mm.
SOLREF = [0.005, 1.0]
SOLIMP = [0.9, 0.95, 0.001, 0.5, 2.0]

COLOURS = ["#db7757", "#76b7e6", "#b5d47a"]


# --- frames ----------------------------------------------------------------------------------


WORLD_FROM_MJ = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)


def world_quaternion(matrix, *, local_y_up=False):
    """xyzw orientation in world. Boxes have Y-up local geometry; links retain native local axes."""
    rotation = WORLD_FROM_MJ @ matrix.reshape(3, 3)
    if local_y_up:
        rotation = rotation @ WORLD_FROM_MJ.T
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, rotation.ravel())
    return quat[[1, 2, 3, 0]].tolist()


def to_world(v) -> list[float]:
    """MuJoCo (x, y, z), +Z up  ->  harness world (x, y, z), +Y up."""
    return [float(v[0]), float(v[2]), float(-v[1])]


def to_mj(p) -> np.ndarray:
    return np.array([p[0], -p[2], p[1]], dtype=float)


def rgba(hex_colour: str, alpha: float = 1.0) -> list[float]:
    h = hex_colour.lstrip("#")
    return [int(h[i : i + 2], 16) / 255 for i in (0, 2, 4)] + [alpha]


def fail(message: str):
    raise ValueError(message)


def png(rgb: np.ndarray) -> bytes:
    """Encode an (h, w, 3) uint8 image as PNG with no dependencies beyond zlib."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[v].tobytes() for v in range(h))

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 3)) + chunk(b"IEND", b""))


# --- robots ----------------------------------------------------------------------------------

PANDA = {
    "id": "panda",
    "label": "Franka Emika Panda (MuJoCo Menagerie)",
    "file": "franka_emika_panda/panda.xml",
    "root": "link0",
    "base_xyz": [-0.4, 0.0, 0.0],  # harness world
    "arm_joints": [f"joint{i}" for i in range(1, 8)],
    "arm_actuators": [f"actuator{i}" for i in range(1, 8)],
    "joint_speed": [2.0, 2.0, 2.0, 2.0, 2.5, 2.5, 2.5],  # rad/s, below the Panda's limits
    "hand": "hand",
    "fingers": ["left_finger", "right_finger"],
    "jaw_type": "parallel",  # opening in metres: the sum of the two finger slides
    "jaw_joints": ["finger_joint1", "finger_joint2"],
    "jaw_actuator": "actuator8",
    "flat_pads": True,
    "gravcomp": True,  # a torque-sensing arm holds its own weight
    "tool_mode": "full",  # 7 joints: the tool points down and the jaw keeps a fixed heading
    "size_scale": 1.0,
    "tcp_offset": [0.0, 0.0, 0.1034],  # in the hand frame: between the fingertip pads
    "open": 0.08,
    "closed": 0.0,
    "jaw_limit": [0.0, 0.08],
    "jaw_speed": 0.1,  # m/s of opening
    "jaw_stiffness": 20000.0,  # N/m on the finger tendon: about 10 N of grip per mm past contact
    "home_tcp": [0.0, 0.32, 0.0],
    "home_q": [0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853],
    "clearance": 0.27,
    "spawn_x": 0.02,
    "goal_x": 0.23,
    "row_z": -0.17,
    "row_spacing": 0.17,
    # Cameras. Overhead: fixed above the bench, looking straight down, image "up" pointing away
    # from the robot. Wrist: on the hand, beside the jaw, looking down between the fingers.
    # MuJoCo cameras look along their -z; xyaxes are the image right and up axes in the parent.
    "cameras": {
        "overhead": {"parent": "world", "pos_world": [0.08, 0.95, 0.0], "xyaxes": [0, -1, 0, 1, 0, 0], "fovy": 55.0},
        "wrist": {"parent": "hand", "pos": [0.075, 0.0, 0.02], "xyaxes": [0, 1, 0, 0.985, 0, 0.174], "fovy": 70.0},
    },
}

SO101 = {
    "id": "so101",
    "label": "SO-101 (MuJoCo Menagerie)",
    "file": "robotstudio_so101/so101.xml",
    "root": "base",
    "base_xyz": [-0.2, 0.0, 0.0],
    "arm_joints": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
    "arm_actuators": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
    "joint_speed": [3.0] * 5,  # rad/s, below the STS3215's no-load speed
    "hand": "gripper",
    "fingers": ["gripper", "moving_jaw_so101_v1"],  # the fixed jaw is part of the gripper body
    "jaw_type": "revolute",  # opening in radians of the moving jaw
    "jaw_joints": ["gripper"],
    "jaw_actuator": "gripper",
    "flat_pads": False,  # Menagerie's SO-101 already grips through thin, stiff jaw pads
    "gravcomp": False,  # hobby servos hold the arm against gravity themselves
    "tool_mode": "axis",  # 5 joints: the tool points down; the jaw's heading follows the base
    "size_scale": 0.65,  # 26 mm blocks on the compact bench, as on ARMATURE's SO-101 rig
    # ARMATURE's grasp centre for this arm: 13 mm up from the fingertip frame, toward the jaw.
    "tcp_offset": [0.009, -0.0002, -0.085],
    "open": 1.1,
    "closed": 0.12,
    "jaw_limit": [-0.174533, 1.74533],
    "jaw_speed": 2.0,  # rad/s
    "home_tcp": [0.025, 0.065, 0.0],
    "home_q": [0.0, -1.0, 1.0, 1.4, 0.0],
    "clearance": 0.065,
    "spawn_x": 0.025,
    "goal_x": 0.065,
    "row_z": -0.06,
    "row_spacing": 0.06,
    "cameras": {
        "overhead": {"parent": "world", "pos_world": [-0.02, 0.55, 0.0], "xyaxes": [0, -1, 0, 1, 0, 0], "fovy": 55.0},
        "wrist": {"existing": "wrist_cam"},  # the camera on the SO-101's own wrist mount
    },
}
ROBOTS = {"panda": PANDA, "so101": SO101}

BLOCK = {"id": "blocks", "label": "Polymer block", "height": 0.04, "grip": 0.04, "size": [0.04, 0.04, 0.04]}
OBJECTS = {"blocks": BLOCK}


# --- scene ------------------------------------------------------------------------------------


class Scene:
    """A compiled MuJoCo model for one robot and one task layout."""

    def __init__(self, menagerie: Path, robot: dict, config: dict, part_specs: list[dict],
                 spawn: list[list[float]], goals: list[list[float]], cameras: list[str] = ()):
        spec = mujoco.MjSpec()
        spec.option.timestep = 1.0 / (CONTROL_HZ * SUBSTEPS)
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        spec.option.noslip_iterations = 3
        world = spec.worldbody

        spec.visual.headlight.diffuse = [0.25, 0.25, 0.25]
        spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
        spec.visual.headlight.specular = [0.0, 0.0, 0.0]
        world.add_light(pos=[0.3, 0.4, 2.0], dir=[-0.15, -0.2, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                        diffuse=[0.5, 0.5, 0.5], specular=[0.0, 0.0, 0.0], castshadow=True)
        spec.add_material(name="bench", rgba=[0.36, 0.38, 0.41, 1], specular=0.0, shininess=0.0, reflectance=0.0)
        for i, colour in enumerate(COLOURS):
            spec.add_material(name=f"part_{i}", rgba=rgba(colour), specular=0.1, shininess=0.1)
        friction = float(config.get("friction", 0.8))
        world.add_geom(name="bench", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1.4, 0.95, 0.05],
                       material="bench", friction=[friction, 0.005, 0.0001])

        # The robot, attached at its base.
        arm = mujoco.MjSpec.from_file(str(menagerie / robot["file"]))
        # The scene's simulation options win; copy them so attaching the model raises no conflict.
        for option in ("timestep", "iterations", "ls_iterations", "impratio", "integrator", "cone", "noslip_iterations"):
            setattr(arm.option, option, getattr(spec.option, option))
        if robot["gravcomp"]:
            for body in arm.bodies:
                body.gravcomp = 1.0
        # Menagerie grips through four 3 mm boxes per finger, close to point contacts. A real Panda
        # fingertip is a flat pad about 17 x 20 mm: grip through one box of that size, its face where
        # the small boxes' faces were.
        for finger in robot["fingers"] if robot["flat_pads"] else []:
            body = arm.body(finger)
            for geom in body.geoms:
                if geom.type == mujoco.mjtGeom.mjGEOM_BOX and geom.contype:
                    geom.contype, geom.conaffinity = 0, 0
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0085, 0.002, 0.0100],
                          pos=[0.0, 0.002, 0.0445], rgba=[0.1, 0.1, 0.1, 1], group=3,
                          friction=[1.0, 0.005, 0.0001], condim=4, solref=SOLREF, solimp=SOLIMP)
        if config.get("padFriction") is not None:
            # Sliding friction of whatever on the fingers touches parts (the pads, or the jaw faces).
            for finger in robot["fingers"]:
                for geom in arm.body(finger).geoms:
                    if geom.contype or geom.conaffinity:
                        geom.friction[0] = float(config["padFriction"])
        hand = arm.body(robot["hand"])
        hand.add_site(name="tcp", pos=robot["tcp_offset"], size=[0.004, 0.004, 0.004], rgba=[1, 0.8, 0, 0.0])
        jaw = arm.actuator(robot["jaw_actuator"])
        k = robot.get("jaw_stiffness")
        if k:
            # Command the opening in metres: tendon length is half the opening.
            jaw.ctrlrange = robot["jaw_limit"]
            jaw.gainprm[0] = 0.5 * k
            jaw.biasprm[0:3] = [0.0, -k, -0.1 * k]
            jaw.forcerange = [-140.0, 140.0]  # tendon force; each finger gets half: up to 70 N, a Franka hand's grasp force
        for key in list(arm.keys):
            arm.delete(key)
        for camera in cameras:
            placement = robot["cameras"].get(camera)
            if placement is None:
                fail(f"No camera '{camera}' on the {robot['id']} rig. Available: {', '.join(robot['cameras'])}")
            if "existing" in placement:
                continue  # a camera the robot model already has
            if placement["parent"] == "world":
                cam = world.add_camera(name=camera, pos=to_mj(placement["pos_world"]), fovy=placement["fovy"])
            else:
                cam = arm.body(placement["parent"]).add_camera(name=camera, pos=placement["pos"], fovy=placement["fovy"])
            cam.alt.type = mujoco.mjtOrientation.mjORIENTATION_XYAXES
            cam.alt.xyaxes = placement["xyaxes"]
        mount = world.add_frame(pos=to_mj(robot["base_xyz"]))
        mount.attach_body(arm.body(robot["root"]), "robot/", "")

        # Parts and target pads.
        mass = float(config.get("mass", 0.06))
        rng = random.Random(int(config.get("seed", 1)) * 7919 + 3)
        for i, (part, position) in enumerate(zip(part_specs, spawn)):
            body = world.add_body(name=f"object_{i}", pos=to_mj(position))
            body.add_freejoint()
            if "objectMasses" in config:
                m = config["objectMasses"][i]
            else:
                m = mass * (0.75 + 0.5 * rng.random()) if config.get("randomize") else mass
            half = [s / 2 for s in part["size"]]
            body.add_geom(name=f"object_{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[half[0], half[2], half[1]], mass=m, material=f"part_{i % 3}",
                          friction=[friction, 0.01, 0.0002], condim=4, solref=SOLREF, solimp=SOLIMP)
        if config.get("task") != "stack":
            for i, goal in enumerate(goals):
                world.add_geom(name=f"target_{i}", type=mujoco.mjtGeom.mjGEOM_BOX, contype=0, conaffinity=0,
                               size=[0.0375, 0.0375, 0.0005], pos=to_mj([goal[0], 0.0005, goal[2]]),
                               rgba=[0.6 * c + 0.25 for c in rgba(COLOURS[i % 3])[:3]] + [1])
        else:
            goal = goals[0]
            world.add_geom(name="target_0", type=mujoco.mjtGeom.mjGEOM_BOX, contype=0, conaffinity=0,
                           size=[0.0375, 0.0375, 0.0005], pos=to_mj([goal[0], 0.0005, goal[2]]),
                           rgba=[0.85, 0.82, 0.7, 1])

        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        m = self.model
        name = lambda kind, n: mujoco.mj_name2id(m, kind, n)  # noqa: E731
        J, A, B = mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_ACTUATOR, mujoco.mjtObj.mjOBJ_BODY
        self.arm_joints = [name(J, "robot/" + j) for j in robot["arm_joints"]]
        self.arm_qpos = [m.jnt_qposadr[j] for j in self.arm_joints]
        self.arm_dof = [m.jnt_dofadr[j] for j in self.arm_joints]
        self.arm_act = [name(A, "robot/" + a) for a in robot["arm_actuators"]]
        self.jaw_qpos = [m.jnt_qposadr[name(J, "robot/" + j)] for j in robot["jaw_joints"]]
        self.jaw_act = name(A, "robot/" + robot["jaw_actuator"])
        self.tcp = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "robot/tcp")
        self.finger_bodies = [name(B, "robot/" + f) for f in robot["fingers"]]
        self.object_bodies = [name(B, f"object_{i}") for i in range(len(part_specs))]
        self.object_qpos = [m.jnt_qposadr[m.body_jntadr[b]] for b in self.object_bodies]
        self.object_dof = [m.jnt_dofadr[m.body_jntadr[b]] for b in self.object_bodies]
        self.limits = [tuple(m.jnt_range[j]) for j in self.arm_joints]
        # Segment ID per geom, in the harness convention: 1 robot, 2 scenery, 10 + i object i.
        object_index = {b: i for i, b in enumerate(self.object_bodies)}
        self.geom_segment = np.full(m.ngeom, 2, dtype=np.uint32)
        for g in range(m.ngeom):
            body = m.geom_bodyid[g]
            name_ = mujoco.mj_id2name(m, B, body) or ""
            if body in object_index:
                self.geom_segment[g] = 10 + object_index[body]
            elif name_.startswith("robot/"):
                self.geom_segment[g] = 1
        self.cameras = {}
        for camera in cameras:
            model_name = robot["cameras"][camera].get("existing", camera)
            cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, model_name)
            if cam_id < 0:
                cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "robot/" + model_name)
            self.cameras[camera] = cam_id
        self.renderer = None
        self.model_hash = None
        self.frame_data = None
        self.link_ids = {m.body(i).name.removeprefix("robot/"): i for i in range(m.nbody)
                         if m.body(i).name.startswith("robot/")}
        self.fixture_ids = {m.geom(i).name: i for i in range(m.ngeom) if m.geom_bodyid[i] == 0}

    def binary_model(self):
        """Avoid serializing meshes on the batch path, or retaining a second model in memory."""
        buffer = np.empty(mujoco.mj_sizeModel(self.model), dtype=np.uint8)
        mujoco.mj_saveModel(self.model, buffer=buffer)
        self.model_hash = hashlib.sha256(buffer).hexdigest()
        return buffer


# --- the backend ------------------------------------------------------------------------------


class MujocoBackend:
    def __init__(self, menagerie: Path):
        self.menagerie = menagerie
        self.rig = None
        self.robot = None
        self.scene: Scene | None = None
        self.episode = None
        # Top-down tool: hand z points down, fingers close along the world (harness) z axis.
        self.tool_rotation = np.array([[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]])

    # -- kinematics --

    def _ik(self, target_world, seed, iterations: int = 60):
        s = self.scene
        m, d = s.model, self.ik_data
        d.qpos[:] = self.scene.data.qpos
        for a, v in zip(s.arm_qpos, seed):
            d.qpos[a] = v
        target = to_mj(target_world)
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        q = np.array(seed, dtype=float)
        residual = float("inf")
        for _ in range(iterations):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            pos = d.site_xpos[s.tcp]
            rot = d.site_xmat[s.tcp].reshape(3, 3)
            dp = target - pos
            residual = float(np.linalg.norm(dp))
            if self.robot["tool_mode"] == "full":
                r_err = self.tool_rotation @ rot.T
                quat = np.zeros(4)
                mujoco.mju_mat2Quat(quat, r_err.flatten())
                dr = np.zeros(3)
                mujoco.mju_quat2Vel(dr, quat, 1.0)
            else:  # the tool body's z axis points up, so the jaw points down; heading is free
                dr = np.cross(rot[:, 2], np.array([0.0, 0.0, 1.0]))
            if residual < 1e-4 and np.linalg.norm(dr) < 1e-3:
                break
            mujoco.mj_jacSite(m, d, jacp, jacr, s.tcp)
            jac = np.vstack([jacp[:, s.arm_dof], 0.3 * jacr[:, s.arm_dof]])
            err = np.concatenate([dp, 0.3 * dr])
            lam = 1e-3
            dq = jac.T @ np.linalg.solve(jac @ jac.T + lam * np.eye(6), err)
            dq = np.clip(dq, -0.2, 0.2)
            q = np.array([min(max(v, lo + 1e-3), hi - 1e-3) for v, (lo, hi) in zip(q + dq, s.limits)])
            for a, v in zip(s.arm_qpos, q):
                d.qpos[a] = v
        return q.tolist(), residual

    def _fk(self, q):
        s = self.scene
        d = self.ik_data
        d.qpos[:] = s.data.qpos
        for a, v in zip(s.arm_qpos, q):
            d.qpos[a] = v
        mujoco.mj_kinematics(self.scene.model, d)
        return to_world(d.site_xpos[s.tcp])

    # -- state --

    def _q(self):
        return [float(self.scene.data.qpos[a]) for a in self.scene.arm_qpos]

    def _width(self):
        d = self.scene.data
        return float(sum(d.qpos[a] for a in self.scene.jaw_qpos))

    def _tcp(self):
        return to_world(self.scene.data.site_xpos[self.scene.tcp])

    def _object(self, i):
        return to_world(self.scene.data.qpos[self.scene.object_qpos[i] : self.scene.object_qpos[i] + 3])

    def _object_speed(self, i):
        d = self.scene.object_dof[i]
        return float(np.linalg.norm(self.scene.data.qvel[d : d + 3]))

    def _object_quat(self, i):
        a = self.scene.object_qpos[i] + 3
        w, x, y, z = self.scene.data.qpos[a : a + 4]
        # Rotate MuJoCo's z-up quaternion into the harness frame (x, y, z) -> (x, z, -y).
        r = np.zeros(9)
        mujoco.mju_quat2Mat(r, np.array([w, x, y, z]))
        return world_quaternion(r, local_y_up=True)

    def _touching(self):
        """For each object, which fingers touch it."""
        s, d, m = self.scene, self.scene.data, self.scene.model
        touched = {i: set() for i in range(len(s.object_bodies))}
        body_index = {b: i for i, b in enumerate(s.object_bodies)}
        for k in range(d.ncon):
            c = d.contact[k]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            for f, finger in enumerate(s.finger_bodies):
                if b1 == finger and b2 in body_index:
                    touched[body_index[b2]].add(f)
                elif b2 == finger and b1 in body_index:
                    touched[body_index[b1]].add(f)
        return touched

    def _grasped(self):
        return [i for i, fingers in self._touching().items() if len(fingers) == 2]

    def _open_threshold(self):
        r = self.robot
        return r["closed"] + OPEN_FRACTION * (r["open"] - r["closed"])

    def _is_open(self):
        threshold = self._open_threshold()
        return self._width() >= threshold or (self.episode["target"][-1] >= threshold and not self._grasped())

    # -- devices --

    def _tracker_spec(self):
        spec = (self.rig.get("peripherals") or {}).get("tracker")
        if not spec:
            return None
        mount = spec.get("mount") or {}
        return {"rate_hz": spec.get("rate_hz", CONTROL_HZ), "noise_m": spec.get("noise_m", 0.0),
                "xyz": mount.get("xyz", [0, 0, 0]), "rpy": mount.get("rpy", [0, 0, 0])}

    def _mount_rotation(self, rpy):
        roll, pitch, yaw = rpy  # applied Z-Y-X, as in the ARMATURE bridge
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        return rz @ ry @ rx

    def _sample_tracker(self):
        spec = self._tracker_spec()
        rot = self._mount_rotation(spec["rpy"])
        inverse = rot.T
        origin = np.array(spec["xyz"], dtype=float)
        objects = []
        for i, part in enumerate(self.episode["parts"]):
            p = inverse @ (np.array(self._object(i)) - origin)
            if spec["noise_m"]:
                p = p + np.array([self.episode["noise"]() for _ in range(3)]) * spec["noise_m"]
            objects.append({"id": i, "class": part["id"], "position": p.tolist(),
                            "orientation": self._object_quat(i)})
        return {"stamp": self.episode["steps"] / CONTROL_HZ, "frame": "tracker", "objects": objects}

    def _refresh_tracker(self, force=False):
        spec = self._tracker_spec()
        if not spec:
            return
        ticks = CONTROL_HZ / spec["rate_hz"]
        period = max(1, math.floor(ticks + 0.5) if self.episode["config"].get("matched") else round(ticks))
        if force or self.episode["steps"] % period == 0:
            self.episode["tracker"] = self._sample_tracker()

    def _describe(self):
        r, s = self.robot, self.scene
        devices = {
            "arm": {
                "kind": "actuator", "type": "serial_arm", "model": r["label"], "interface": "joint_position",
                "control_hz": CONTROL_HZ,
                "joints": [{"name": n, "unit": "rad", "lower": float(lo), "upper": float(hi)}
                           for n, (lo, hi) in zip(r["arm_joints"], s.limits)],
                "frames": {"world": "right-handed, +Y up, metres; bench top at y = 0",
                           "base": {"parent": "world", "xyz": r["base_xyz"], "note": "URDF base, +Z up"},
                           "tcp": "between the fingertip pads"},
                "read": {"position": "rad[]", "velocity": "rad/s[]", "tcp": "[x, y, z] in world, metres"},
                "write": {"position": "absolute joint targets, rad[]; servo is velocity limited"},
                "services": {
                    "ik": {"params": {"position": "[x, y, z] in world", "seed": "optional joint vector"},
                           "returns": {"position": "joint vector", "residual": "metres"},
                           "note": "Damped least squares to a position with a fixed top-down tool orientation."},
                    "fk": {"params": {"position": "joint vector"}, "returns": {"tcp": "[x, y, z] in world"}},
                },
            },
            "gripper": {
                "kind": "actuator", "type": "parallel_jaw" if r["jaw_type"] == "parallel" else "revolute_jaw",
                "interface": "position", "unit": "m" if r["jaw_type"] == "parallel" else "rad",
                "lower": r["jaw_limit"][0], "upper": r["jaw_limit"][1], "open": r["open"], "closed": r["closed"],
                "speed": r["jaw_speed"],
                "read": {"position": "current opening", "object_detected": "true while both fingers touch the same object"},
                "write": {"position": "absolute opening target; the jaw is a stiff position servo, so closing "
                                       "past contact sets the squeeze"},
            },
        }
        tracker = self._tracker_spec()
        if tracker:
            devices["tracker"] = {
                "kind": "sensor", "type": "object_tracker", "rate_hz": tracker["rate_hz"], "noise_m": tracker["noise_m"],
                "frame": "tracker",
                "mount": {"parent": "world", "xyz": tracker["xyz"], "rpy": tracker["rpy"],
                          "convention": "world_T_tracker; rpy applied Z-Y-X"},
                "read": {"stamp": "seconds of simulated time when the sample was taken",
                         "objects": "[{id, class, position [x, y, z], orientation [x, y, z, w]}] in the tracker frame"},
                "note": "Simulated ideal tracker fed from simulator ground truth plus configured noise.",
            }
        return devices

    # -- evaluator (privileged) --

    def _target_distance(self, a, b):
        return math.dist(self._object(a), self.episode["goals"][b])

    def _holds(self, rel):
        e = self.episode
        tol = e["tolerance"]
        kind, a, b = rel
        if kind == "at":
            return self._target_distance(a, b) < tol.get("at_m", AT_TOLERANCE_M)
        top, bottom = self._object(a), self._object(b)
        gap = (e["parts"][a]["height"] + e["parts"][b]["height"]) / 2
        lateral = tol.get("on_lateral_m") or e["parts"][b]["grip"] / 2
        return (abs(top[1] - bottom[1] - gap) < tol.get("on_vertical_m", ON_VERTICAL_M)
                and math.hypot(top[0] - bottom[0], top[2] - bottom[2]) < lateral)

    @staticmethod
    def _relation_name(rel):
        kind, a, b = rel
        return f"{kind}(object_{a},{'target' if kind == 'at' else 'object'}_{b})"

    def _held_object(self):
        grasped = self._grasped()
        if not grasped:
            return -1
        tcp = self._tcp()
        return min(grasped, key=lambda i: math.dist(self._object(i), tcp))

    def _relations(self):
        out = set()
        held = self._held_object()
        if held >= 0:
            out.add(f"held(object_{held})")
        n, g = len(self.episode["parts"]), len(self.episode["goals"])
        for a in range(n):
            for b in range(g):
                if self._holds(("at", a, b)):
                    out.add(self._relation_name(("at", a, b)))
            for b in range(n):
                if a != b and self._holds(("on", a, b)):
                    out.add(self._relation_name(("on", a, b)))
        return out

    def _log(self, event):
        e = self.episode
        if len(e["events"]) < MAX_EVENTS:
            e["events"].append({"step": e["steps"], "mark": e["mark"], **event})

    def _record_step(self):
        e = self.episode
        relations = self._relations()
        for r in relations - e["relations"]:
            self._log({"relation": r, "holds": True})
        is_open = self._is_open()
        for r in e["relations"] - relations:
            self._log({"relation": r, "holds": False, "gripper_open": is_open})
            if r.startswith("held("):
                i = int(r[len("held(object_"):-1])
                rest = e["parts"][i]["height"] / 2
                if not is_open and self._object(i)[1] > rest + LIFT_MARGIN_M:
                    e["slipped"] = True
            elif r in e["goal_names"]:
                obj = r[r.index("(") + 1 : r.index(",")]
                if f"held({obj})" not in e["relations"]:
                    e["disturbed"] = r
        e["relations"] = relations
        held = self._held_object()
        if held >= 0:
            e["milestones"][held]["grasped"] = True
            if self._object(held)[1] > e["parts"][held]["height"] / 2 + LIFT_MARGIN_M:
                e["milestones"][held]["lifted"] = True
        settled = (all(self._holds(r) for r in e["goal"]) and is_open
                   and all(self._object_speed(i) < STILL_SPEED for i in range(len(e["parts"]))))
        e["stable"] = e["stable"] + 1 if settled else 0
        e["success"] = e["stable"] >= STABLE_STEPS
        box = (self.rig.get("safety") or {}).get("workspace")
        if box and not e["success"]:
            tcp = self._tcp()
            axis = next((k for k in range(3) if tcp[k] < box["min"][k] or tcp[k] > box["max"][k]), None)
            if axis is not None:
                e["violation"] = {"step": e["steps"], "mark": e["mark"], "tcp": tcp, "axis": "xyz"[axis], "workspace": box}
                self._log({"safety_violation": f"tcp left the workspace along {'xyz'[axis]}"})
        e["truncated"] = e["steps"] >= e["max_steps"]
        e["done"] = e["success"] or e["truncated"] or bool(e["violation"])
        if e["steps"] % TRACE_STRIDE == 0 or e["done"]:
            self._trace_row()

    def _trace_row(self):
        e = self.episode
        e["trace"].append({"step": e["steps"], "mark": e["mark"], "q": self._q() + [self._width()], "tcp": self._tcp(),
                           "objects": [self._object(i) for i in range(len(e["parts"]))],
                           "grasped": bool(self._grasped())})

    def _report(self):
        e = self.episode
        goal = []
        for r in e["goal"]:
            item = {"relation": self._relation_name(r), "holds": self._holds(r)}
            if r[0] == "at":
                item["error_m"] = self._target_distance(r[1], r[2])
            goal.append(item)
        milestones = [{"object": f"object_{i}", "grasped": m["grasped"], "lifted": m["lifted"],
                       "placed": any(r[1] == i for r in e["goal"]) and all(self._holds(r) for r in e["goal"] if r[1] == i)}
                      for i, m in enumerate(e["milestones"])]
        stages = [v for m in milestones for v in (m["grasped"], m["lifted"], m["placed"])]
        progress = float(e["success"]) if e["success"] or not stages else sum(stages) / len(stages)
        outcome = "success"
        if not e["success"]:
            if e["violation"]:
                outcome = "safety_violation"
            elif any(self._object(i)[1] < -0.1 for i in range(len(e["parts"]))):
                outcome = "fell"
            elif not any(m["grasped"] for m in milestones):
                outcome = "never_grasped"
            elif e["slipped"]:
                outcome = "slipped"
            elif not self._is_open():
                outcome = "not_released"
            elif e["disturbed"]:
                outcome = "disturbed"
            else:
                outcome = "off_target"
        errors = [b["error_m"] for b in e["beliefs"] if "error_m" in b]
        return {
            "success": e["success"], "outcome": outcome, "progress": progress, "steps": e["steps"],
            "sim_seconds": e["steps"] / CONTROL_HZ, "step_budget": e["max_steps"],
            "out_of_budget": e["steps"] >= e["max_steps"] and not e["success"],
            "goal": goal, "goal_error_m": [g["error_m"] for g in goal if "error_m" in g],
            "milestones": milestones, "safety_violation": e["violation"], "disturbed": e["disturbed"],
            "limit_clamps": e["limit_clamps"], "last_mark": e["mark"],
            "beliefs": {"checked": len(e["beliefs"]), "wrong": sum(1 for b in e["beliefs"] if b.get("correct") is False),
                        "max_position_error_m": max(errors) if errors else None,
                        "worst": [b for b in e["beliefs"] if b.get("correct") is False or b.get("error_m", 0) > 0.005][:10]},
            "events": e["events"],
        }

    # -- layout --

    def _layout(self, config, count):
        r = self.robot
        base = OBJECTS[config.get("object", "blocks")]
        k = r["size_scale"]
        part = {**base, "height": base["height"] * k, "grip": base["grip"] * k, "size": [v * k for v in base["size"]]}
        parts = [dict(part) for _ in range(count)]
        rng = random.Random(int(config["seed"]))
        spawn = []
        for i in range(count):
            x = r["spawn_x"] + ((rng.random() - 0.5) * 0.055 if config.get("randomize") else 0.0)
            z = r["row_z"] + i * r["row_spacing"] + ((rng.random() - 0.5) * 0.035 if config.get("randomize") else 0.0)
            spawn.append([x, part["height"] / 2 + 0.001, z])
        for i, p in enumerate(config.get("spawnPositions") or []):
            if i < count:
                spawn[i] = [p[0], parts[i]["height"] / 2 + 0.001, p[2]]
        if "goalPositions" in config:
            goals = config["goalPositions"]
        elif config.get("task") == "stack":
            goals, height = [], 0.0
            for p in parts:
                goals.append([r["goal_x"], height + p["height"] / 2 + 0.001, 0.0])
                height += p["height"]
        else:
            goals = [[r["goal_x"], p["height"] / 2 + 0.001, r["row_z"] + i * r["row_spacing"]] for i, p in enumerate(parts)]
        return parts, spawn, goals

    # -- protocol handlers --

    def hello(self):
        return {"protocol": PROTOCOL, "backend": "mujoco", "version": mujoco.__version__, "home": str(self.menagerie),
                "robots": sorted(ROBOTS), "control_hz": CONTROL_HZ,
                "capabilities": {"stateFrames": 1, "binaryModel": 1, "capture": True, "mirror": False, "replay": False,
                                 "scene": ["spawnPositions", "friction", "padFriction", "mass", "randomize",
                                           "objectCount", "maxSteps", "matched", "objectMasses", "goalPositions"],
                                 "tasks": ["transfer", "stack"], "objects": sorted(OBJECTS)},
                "fidelity": ("MuJoCo rigid-body dynamics with soft contacts and friction cones; position-servo "
                             "actuators with gravity compensation. Closer to hardware than a kinematic simulator, "
                             "but contact parameters are not identified against a real robot.")}

    def configure(self, rig=None, inspectorCameras=False):
        if type(inspectorCameras) is not bool:
            fail("inspectorCameras must be a boolean.")
        if not rig or not rig.get("robot"):
            fail("Rig manifest needs a robot.")
        if rig["robot"] not in ROBOTS:
            fail(f"Unknown robot '{rig['robot']}'. Available: {', '.join(sorted(ROBOTS))}")
        self.rig, self.robot = rig, ROBOTS[rig["robot"]]
        self.inspector_cameras = inspectorCameras
        self.episode = None
        self._build({"task": "transfer", "seed": 1}, 3)
        return {"devices": self._describe(), "safety": rig.get("safety")}

    def _build(self, config, count):
        parts, spawn, goals = self._layout(config, count)
        camera_spec = (self.rig.get("peripherals") or {}).get("cameras") or {}
        self.capture_names = tuple(camera_spec.get("names", []))
        # Include the ordinary camera placements in evaluator snapshots only.
        # Never modify the rig, register new devices or allow extra capture calls.
        cameras = list(self.capture_names)
        if self.inspector_cameras:
            cameras.extend(name for name in self.robot["cameras"] if name not in cameras)
        if self.scene is not None and self.scene.renderer is not None:
            self.scene.renderer.close()
        self.scene = Scene(self.menagerie, self.robot, config, parts, spawn, goals, cameras)
        # Set the render target before hashing the MJB. Capturing an image must preserve model identity.
        if cameras:
            render = self.scene.model.vis.global_
            self.scene.width = int(camera_spec.get("width", 640))
            self.scene.height = int(camera_spec.get("height", 480))
            if min(self.scene.width, self.scene.height) <= 0:
                fail("Camera width and height must be positive.")
            render.offwidth = max(render.offwidth, self.scene.width)
            render.offheight = max(render.offheight, self.scene.height)
        self.ik_data = mujoco.MjData(self.scene.model)
        return parts, spawn, goals

    def reset(self, scene=None, goal=None, tolerance=None, seed=1):
        if self.rig is None:
            fail("No rig: call configure first.")
        scene = dict(scene or {})
        for key in ("spawn", "vary"):
            if key in scene:
                fail(f"scene.{key} is expanded by the harness; send spawnPositions and physics values.")
        task = scene.get("task", "transfer")
        if task not in ("transfer", "stack"):
            fail(f"The MuJoCo backend supports tasks 'transfer' and 'stack', not '{task}'.")
        if scene.get("object", "blocks") not in OBJECTS:
            fail(f"The MuJoCo backend supports objects {', '.join(OBJECTS)}, not '{scene.get('object')}'.")
        for key in ("at_m", "on_lateral_m", "on_vertical_m"):
            if tolerance and key in tolerance and not tolerance[key] > 0:
                fail(f"tolerance.{key} must be positive.")
        config = {"maxSteps": 1800, **scene, "seed": int(seed)}
        count = int(config.get("objectCount", 3))
        matched = config.get("matched")
        if "matched" in config:
            if (not isinstance(matched, dict) or matched.get("version") != 1 or matched.get("seed") != seed
                    or matched.get("robot") != self.robot["id"] or type(matched.get("trackerSeed")) is not int
                    or matched.get("tracker") != (self.rig.get("peripherals") or {}).get("tracker")
                    or config.get("randomize") is not False):
                fail("Expected a resolved matched v1 scene for this rig and seed.")
            if any(len(config.get(k, [])) != count for k in ("spawnPositions", "goalPositions", "objectMasses")):
                fail("Matched scenes require a spawn, goal and mass for every part.")
        if "objectMasses" in config:
            masses = config["objectMasses"]
            if len(masses) != count or not all(type(m) in (int, float) and math.isfinite(m) and m > 0 for m in masses):
                fail("objectMasses must contain one positive mass per part.")
        if "goalPositions" in config:
            targets = config["goalPositions"]
            if len(targets) != count or not all(len(t) == 3 and all(map(math.isfinite, t)) for t in targets):
                fail("goalPositions must contain one finite xyz vector per part.")
        parts, spawn, goals = self._build(config, count)
        s, r = self.scene, self.robot

        if matched and not np.allclose(s.model.body_mass[s.object_bodies], config["objectMasses"], rtol=1e-12, atol=0):
            fail("MuJoCo body masses differ from the matched scene.")

        # Home: the Menagerie posture, then IK onto the home tool point with the tool pointing down.
        d = s.data
        for a, v in zip(s.arm_qpos, r["home_q"]):
            d.qpos[a] = v
        q, _ = self._ik(r["home_tcp"], r["home_q"], iterations=200)
        for a, v in zip(s.arm_qpos, q):
            d.qpos[a] = v
        for a in s.jaw_qpos:
            d.qpos[a] = r["open"] / len(s.jaw_qpos)
        for act, v in zip(s.arm_act, q):
            d.ctrl[act] = v
        d.ctrl[s.jaw_act] = r["open"]
        mujoco.mj_forward(s.model, d)
        for _ in range(SUBSTEPS * 6):  # let the parts settle on the bench
            mujoco.mj_step(s.model, d)

        n = len(parts)
        if goal:
            relations = []
            for item in goal:
                a = self._index(item.get("a"), "object", n)
                if item.get("rel") == "at":
                    relations.append(("at", a, self._index(item.get("b"), "target", len(goals))))
                elif item.get("rel") == "on":
                    relations.append(("on", a, self._index(item.get("b"), "object", n)))
                else:
                    fail(f"Unknown goal relation '{item.get('rel')}'. Supported: at, on.")
        else:
            relations = [("at", i, i) for i in range(n)]
        self.episode = {
            "noise": tracker_noise(seed, matched), "steps": 0, "max_steps": int(config["maxSteps"]),
            "target": list(q) + [r["open"]], "setpoint": list(q) + [r["open"]],
            "mark": "start", "marks": [[0, "start"]], "goal": relations,
            "goal_names": {self._relation_name(x) for x in relations}, "tolerance": tolerance or {},
            "parts": parts, "goals": goals, "disturbed": None, "relations": set(),
            "milestones": [{"grasped": False, "lifted": False} for _ in parts], "events": [], "beliefs": [],
            "trace": [], "actions": [], "stable": 0, "success": False, "done": False, "truncated": False,
            "slipped": False, "violation": None, "limit_clamps": 0, "tracker": None, "config": config,
        }
        self.episode["relations"] = self._relations()
        self._refresh_tracker(force=True)
        self._trace_row()
        tol = tolerance or {}
        return {
            "seed": seed, "control_hz": CONTROL_HZ, "step_budget": self.episode["max_steps"],
            "layout": {
                "frame": "world",
                "goal": [{"rel": k, "a": f"object_{a}", "b": f"{'target' if k == 'at' else 'object'}_{b}"} for k, a, b in relations],
                "targets": [{"name": f"target_{i}", "position": g, "note": "object centre when placed"} for i, g in enumerate(goals)],
                "parts": [{"name": f"object_{i}", "tracker_id": i, "class": p["id"], "height_m": p["height"],
                           "grip_width_m": p["grip"]} for i, p in enumerate(parts)],
                "home_tcp": r["home_tcp"], "clearance_height_m": r["clearance"],
                "tolerance": {"at_m": tol.get("at_m", AT_TOLERANCE_M), "on_vertical_m": tol.get("on_vertical_m", ON_VERTICAL_M),
                              "on_lateral_m": tol.get("on_lateral_m"),
                              "note": "at: 3D distance from part centre to target. on: centre heights differ by the two "
                                      "half-heights within on_vertical_m, and centres are within on_lateral_m horizontally "
                                      "(null: half the lower part's grip width)."},
            },
        }

    @staticmethod
    def _index(name, prefix, count):
        if not isinstance(name, str) or not name.startswith(prefix + "_") or not name[len(prefix) + 1 :].isdigit() \
                or int(name[len(prefix) + 1 :]) >= count:
            fail(f"Unknown {prefix} '{name}' in task goal.")
        return int(name[len(prefix) + 1 :])

    def _need(self):
        if self.episode is None:
            fail("No episode: call reset first.")
        return self.episode

    def read(self, device=None):
        e = self._need()
        stamp = e["steps"] / CONTROL_HZ
        if device == "arm":
            s = self.scene
            return {"stamp": stamp, "position": self._q(),
                    "velocity": [float(s.data.qvel[dof]) for dof in s.arm_dof], "tcp": self._tcp()}
        if device == "gripper":
            return {"stamp": stamp, "position": self._width(), "object_detected": bool(self._grasped())}
        if device == "tracker" and self._tracker_spec():
            return e["tracker"]
        fail(f"Unknown device '{device}'.")

    def write(self, device=None, command=None):
        e = self._need()
        command = command or {}
        if device == "arm":
            q = command.get("position")
            n = len(self.scene.arm_joints)
            if not isinstance(q, list) or len(q) != n or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in q):
                fail(f"arm position must be {n} finite numbers.")
            for i, (v, (lo, hi)) in enumerate(zip(q, self.scene.limits)):
                if v < lo or v > hi:
                    e["limit_clamps"] += 1
                e["target"][i] = min(max(float(v), lo), hi)
            return {}
        if device == "gripper":
            v = command.get("position")
            if not isinstance(v, (int, float)) or not math.isfinite(v):
                fail("gripper position must be a finite number.")
            lo, hi = self.robot["jaw_limit"]
            e["target"][-1] = min(max(float(v), lo), hi)
            return {}
        fail(f"Device '{device}' does not accept commands.")

    def call(self, device=None, method=None, params=None):
        self._need()
        params = params or {}
        if device != "arm":
            fail(f"Device '{device}' has no services.")
        if method == "ik":
            position = params.get("position")
            if not isinstance(position, list) or len(position) != 3:
                fail("ik position must be 3 finite numbers.")
            q, residual = self._ik(position, params.get("seed") or self._q())
            return {"position": q, "residual": residual}
        if method == "fk":
            return {"tcp": self._fk(params.get("position"))}
        fail(f"Unknown arm service '{method}'.")

    def step(self, n=1, actions=False, frames=False):
        e = self._need()
        if e["done"]:
            fail("Episode ended; call reset.")
        s, r = self.scene, self.robot
        dt = 1.0 / CONTROL_HZ
        limits = r["joint_speed"] + [r["jaw_speed"]]
        if type(frames) is not bool:
            fail("frames must be a boolean.")
        snapshots = []
        for _ in range(int(n)):
            if e["done"]:
                break
            e["actions"].append(list(e["target"]))
            # Velocity-limited servo: the setpoint moves toward the target at the joint speed limit.
            for i, (target, speed) in enumerate(zip(e["target"], limits)):
                delta = target - e["setpoint"][i]
                step = speed * dt
                e["setpoint"][i] += max(-step, min(step, delta))
            for act, v in zip(s.arm_act, e["setpoint"][:-1]):
                s.data.ctrl[act] = v
            s.data.ctrl[s.jaw_act] = e["setpoint"][-1]
            for _ in range(SUBSTEPS):
                mujoco.mj_step(s.model, s.data)
            e["steps"] += 1
            self._record_step()
            self._refresh_tracker()
            if frames:
                snapshots.append(self.frame())
        result = {"step": e["steps"], "stamp": e["steps"] / CONTROL_HZ, "done": e["done"]}
        if frames:
            result["frames"] = snapshots
        return result

    def capture(self, camera="overhead"):
        """One camera image: RGB (PNG), depth (float32 metres along the optical axis, NaN where
        nothing was hit), segments (uint32: 0 background, 1 robot, 2 scenery, 10 + i object i,
        not anonymised: the harness shuffles them) and calibration, in the harness world frame."""
        e = self._need()
        s = self.scene
        if camera not in self.capture_names:
            fail(f"No camera '{camera}'. This rig has: {', '.join(self.capture_names) or 'none'}.")
        width, height = s.width, s.height
        if s.renderer is None or (s.renderer.width, s.renderer.height) != (width, height):
            if s.renderer is not None:
                s.renderer.close()
            s.renderer = mujoco.Renderer(s.model, height, width)
        r, cam = s.renderer, s.cameras[camera]
        r.disable_depth_rendering()
        r.disable_segmentation_rendering()
        r.update_scene(s.data, camera=cam)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(s.data, camera=cam)
        depth = r.render().astype(np.float32)
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(s.data, camera=cam)
        seg = r.render()
        r.disable_segmentation_rendering()
        far = s.model.vis.map.zfar * s.model.stat.extent
        depth[depth >= 0.99 * far] = np.nan
        ids, types = seg[..., 0], seg[..., 1]
        segments = np.zeros(ids.shape, dtype=np.uint32)
        geoms = (types == int(mujoco.mjtObj.mjOBJ_GEOM)) & (ids >= 0)
        segments[geoms] = s.geom_segment[ids[geoms]]
        # Calibration. Optical frame: +x right, +y down, +z forward (MuJoCo cameras look along -z).
        fovy = math.radians(float(s.model.cam_fovy[cam]))
        f = (height / 2) / math.tan(fovy / 2)
        K = [[f, 0.0, width / 2], [0.0, f, height / 2], [0.0, 0.0, 1.0]]
        rot_cam = s.data.cam_xmat[cam].reshape(3, 3)
        rot_opt = rot_cam @ np.diag([1.0, -1.0, -1.0])
        rot_world = WORLD_FROM_MJ @ rot_opt
        origin = to_world(s.data.cam_xpos[cam])
        world_from_optical = [list(map(float, rot_world[i])) + [origin[i]] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]
        return {
            "camera": camera, "width": width, "height": height, "K": K, "world_from_optical": world_from_optical,
            "step": e["steps"], "stamp": e["steps"] / CONTROL_HZ,
            "object_ids": [10 + i for i in range(len(e["parts"]))],
            "rgb_png": base64.b64encode(png(rgb)).decode("ascii"),
            "depth": base64.b64encode(depth.tobytes()).decode("ascii"),
            "segments": base64.b64encode(segments.tobytes()).decode("ascii"),
        }

    def frame(self):
        """One complete evaluator snapshot. Never run forward dynamics on the live integration data."""
        e = self._need()
        s = self.scene
        m = s.model
        if s.model_hash is None:
            s.binary_model()
        # mj_step has advanced qpos but its derived poses still belong to the last substep.
        # Compute all transforms at the tick boundary, without disturbing contacts or warm starts.
        if s.frame_data is None:
            s.frame_data = mujoco.MjData(m)
        d = s.frame_data
        d.qpos[:] = s.data.qpos
        mujoco.mj_fwdPosition(m, d)
        links = [{"name": name, "position": to_world(d.xpos[i]), "quaternion": world_quaternion(d.xmat[i])}
                 for name, i in s.link_ids.items()]
        objects = [{"name": f"object_{i}", "position": to_world(d.xpos[body]),
                    "quaternion": world_quaternion(d.xmat[body], local_y_up=True),
                    "size": list(e["parts"][i]["size"]), "color": COLOURS[i % len(COLOURS)]}
                   for i, body in enumerate(s.object_bodies)]
        fixtures = []
        for name, i in s.fixture_ids.items():
            material = m.geom_matid[i]
            color = m.mat_rgba[material] if material >= 0 else m.geom_rgba[i]
            fixtures.append({
                "name": name, "position": to_world(d.geom_xpos[i]),
                "quaternion": world_quaternion(d.geom_xmat[i], local_y_up=True),
                "size": (2 * m.geom_size[i, [0, 2, 1]]).tolist(),
                "shape": "plane" if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE else "box",
                "color": "#" + "".join(f"{round(float(c) * 255):02x}" for c in color[:3]),
            })
        cameras = [{"name": name, "position": to_world(d.cam_xpos[i]), "quaternion": world_quaternion(d.cam_xmat[i]),
                    "inspectorOnly": name not in self.capture_names,
                    "fovy": float(m.cam_fovy[i]), "width": s.width, "height": s.height}
                   for name, i in s.cameras.items()]
        contacts = []
        wrench = np.empty(6)
        for i, contact in enumerate(s.data.contact):
            if contact.efc_address < 0:
                continue
            mujoco.mj_contactForce(m, s.data, i, wrench)
            a, b = (m.body(m.geom_bodyid[g]).name.removeprefix("robot/") for g in contact.geom)
            # Rows of contact.frame are the normal and two tangent axes in MuJoCo's world.
            # mj_contactForce reports the wrench exerted by geom 1 on geom 2 in that basis.
            axes = contact.frame.reshape(3, 3)
            contacts.append({"a": a, "b": b, "normalN": float(wrench[0]), "point": to_world(contact.pos),
                             "normal": to_world(axes[0]), "forceN": to_world(axes.T @ wrench[:3])})
        held = self._held_object()
        return {
            "version": 1, "backend": "mujoco", "robot": self.robot["id"], "modelHash": s.model_hash,
            "step": e["steps"], "stamp": e["steps"] / CONTROL_HZ, "frame": "world", "up": "+Y",
            "units": {"position": "m", "angle": "rad", "time": "s", "force": "N", "torque": "N·m",
                      "gripper": "m" if self.robot["jaw_type"] == "parallel" else "rad"},
            "task": e["config"].get("task", "transfer"), "goals": [list(g) for g in e["goals"]],
            "q": self._q(), "gripper": self._width(), "tcp": to_world(d.site_xpos[s.tcp]),
            "links": links, "objects": objects, "fixtures": fixtures, "cameras": cameras,
            "mark": e["mark"], "target": list(e["target"]), "gripperOpen": self._is_open(),
            "heldObject": f"object_{held}" if held >= 0 else None,
            "contactStamp": e["steps"] / CONTROL_HZ - m.opt.timestep,
            "contacts": contacts, "torques": s.data.qfrc_actuator[s.arm_dof].tolist(),
            "ctrl": s.data.ctrl.tolist(), "velocity": s.data.qvel[s.arm_dof].tolist(),
        }

    def model(self):
        """Trusted evaluator export of this exact scene, integration state and servo parameters."""
        e = self._need()
        s, r = self.scene, self.robot
        spec = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        state = np.empty(mujoco.mj_stateSize(s.model, spec))
        mujoco.mj_getState(s.model, s.data, state, spec)
        binary = s.binary_model()
        return {
            "version": 1, "mujocoVersion": mujoco.__version__, "robot": r["id"], "modelHash": s.model_hash,
            "mjb": base64.b64encode(binary).decode("ascii"), "state": state.tolist(), "stateSpec": spec,
            "step": e["steps"], "substeps": SUBSTEPS, "controlHz": CONTROL_HZ,
            "speedLimits": r["joint_speed"] + [r["jaw_speed"]], "setpoint": list(e["setpoint"]),
            "target": list(e["target"]), "actuatorIds": s.arm_act + [s.jaw_act],
            "qposIds": list(map(int, s.arm_qpos + s.jaw_qpos)), "jawCount": len(s.jaw_qpos),
            "limits": [list(pair) for pair in s.limits] + [list(r["jaw_limit"])],
            "linkBodyIds": dict(s.link_ids), "fixtureGeomIds": dict(s.fixture_ids), "frame": self.frame(),
            "fingerBodyIds": list(s.finger_bodies), "openThreshold": self._open_threshold(),
            "objectBodyIds": list(s.object_bodies), "tcpSiteId": s.tcp, "cameraIds": dict(s.cameras),
        }

    def mirror(self):
        fail("MuJoCo uses stateFrames for browser display. Request frame instead of mirror.")

    def mark(self, label=None):
        e = self._need()
        e["mark"] = str(label)
        e["marks"].append([e["steps"], e["mark"]])
        return {}

    def claim(self, kind=None, id=None, position=None):
        e = self._need()
        entry = {"step": e["steps"], "mark": e["mark"], "kind": kind, "id": id}
        if kind == "object_position":
            if not isinstance(id, int) or not 0 <= id < len(e["parts"]):
                fail(f"claim: unknown object id {id}.")
            entry["error_m"] = math.dist(position, self._object(id))
        elif kind == "holding":
            entry["correct"] = self._held_object() == (-1 if id is None else id)
        else:
            fail(f"Unknown claim kind '{kind}'. Supported: object_position, holding.")
        if len(e["beliefs"]) < MAX_EVENTS:
            e["beliefs"].append(entry)
        return {}

    def finish(self):
        self._need()
        result = {"report": self._report(), "trace": self.episode["trace"], "replay": None}
        self.episode = None
        return result


def main():
    # MuJoCo writes warnings to MUJOCO_LOG.TXT in the working directory, which is the user's
    # workspace. Send them to stderr instead. (On macOS it warns that depth precision is limited;
    # measured at bench range, back-projected depth is within 2 mm.)
    # Each distinct warning once: the harness reads stderr only when the backend exits, so a
    # warning repeated every episode could fill the pipe and block.
    seen: set[str] = set()

    def warn(message: str) -> None:
        if message not in seen and len(seen) < 50:
            seen.add(message)
            print(f"mujoco: {message}", file=sys.stderr, flush=True)

    mujoco.set_mju_user_warning(warn)
    menagerie = Path(sys.argv[1] if len(sys.argv) > 1 else "").expanduser().resolve()
    if not (menagerie / PANDA["file"]).is_file():
        print(json.dumps({"ok": False, "error": f"MuJoCo Menagerie not found at {menagerie}"}), flush=True)
        return
    backend = MujocoBackend(menagerie)
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            request = json.loads(line)
            op = request.pop("op", None)
            handler = getattr(backend, op, None) if op and not op.startswith("_") else None
            if handler is None:
                fail(f"Unknown op '{op}'.")
            response = {"ok": True, "result": handler(**request)}
        except Exception as error:  # noqa: BLE001 - every failure goes back to the harness as a message
            response = {"ok": False, "error": f"{type(error).__name__}: {error}" if not isinstance(error, ValueError) else str(error)}
        sys.stdout.write(json.dumps(response) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
