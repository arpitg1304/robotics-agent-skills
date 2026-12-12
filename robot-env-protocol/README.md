# robot-env-protocol

A small protocol for connecting **any simulator or robot** to **any agent harness**. A backend
writes one adapter; a harness speaks one protocol: n + m integrations instead of n × m.

<p align="center">
  <img src="docs/n-plus-m.svg" alt="Without a standard, three harnesses and four simulators need twelve custom integrations. With robot-env-protocol, each connects once: seven connections. The protocol has a device channel that goes to the robot program and an evaluator channel with ground truth that goes only to the judge. ARMATURE and MuJoCo adapters exist; Isaac, ManiSkill, Genesis and real robots are adapters anyone can write and check with the conformance suite." width="900">
</p>

It has two channels:

- **The device channel:** what a robot program may use. Device descriptors (units, limits,
  frames), the task layout, sensor reads, actuator writes, services such as IK, and time.
  A real robot can offer exactly this, so a program developed in simulation runs on hardware
  unchanged.
- **The evaluator channel:** ground truth, for whoever judges the run. Whether the goal holds,
  how far each part is from its target, when each relation changed, and how right the program's
  beliefs were. It never reaches the program, which is what makes blind development and honest
  held-out scores possible.

Gymnasium-style interfaces exchange observation and action arrays for learning; this one
describes devices for programs, and keeps the judge's view separate.

**Status:** version 1, experimental. Two reference adapters: ARMATURE (JavaScript) and MuJoCo
(Python, with the MuJoCo Menagerie Panda and SO-101). The [`rah` harness](../harness/README.md)
in this repository is built on it.

## What is here

| Path | What it is |
| --- | --- |
| [PROTOCOL.md](PROTOCOL.md) | The specification: transport, conventions, every operation, what a harness adds, how to write a backend |
| [`robot_env_protocol/schemas/`](robot_env_protocol/schemas/) | JSON Schemas for `hello`, device descriptors, `reset`, `capture` and `finish` |
| `robot_env_protocol/client.py` | `Backend`: starts an adapter process and exchanges requests with it |
| `robot_env_protocol/adapters/` | The reference adapters, [ARMATURE](robot_env_protocol/adapters/armature/README.md) and [MuJoCo](robot_env_protocol/adapters/mujoco/README.md), and how to find and install them |
| `robot_env_protocol/scenes.py` | Scene expansion for harnesses: scattered and clustered layouts and physics ranges, drawn per seed |
| `robot_env_protocol/conformance/` | The conformance suite: checks any adapter against the specification |

The Python package has no dependencies. Adapters run as separate processes with their own
(MuJoCo, for example, in its own Python environment).

## Install

```bash
pip install ./robot-env-protocol                    # from a clone of this repository, or:
pip install "robot-env-protocol @ git+https://github.com/arpitg1304/robotics-agent-skills#subdirectory=robot-env-protocol"
```

The adapters need their simulators. The `rah` harness installs them: `rah setup mujoco`,
`rah setup armature`.

## Drive a backend from a harness

```python
from robot_env_protocol import Backend

rig = {"name": "my-rig", "robot": "panda", "backend": {"type": "mujoco"},
       "peripherals": {"cameras": {"names": ["overhead"], "width": 640, "height": 480}}}

with Backend(rig["backend"]) as backend:
    devices = backend.request("configure", rig=rig)["devices"]
    layout = backend.request("reset", scene={"task": "stack", "objectCount": 3}, seed=1)["layout"]
    q = backend.request("call", device="arm", method="ik", params={"position": layout["home_tcp"]})["position"]
    backend.request("write", device="arm", command={"position": q})
    backend.request("step", n=30)
    image = backend.request("capture", camera="overhead")      # if backend.capabilities["capture"]
    report = backend.request("finish")["report"]              # the evaluator channel
```

A harness decides what its programs may see. `rah`, for example, gives programs only the
device channel, shuffles segment IDs so parts must be recognised by appearance, and in blind runs
hides the report from the developer as well.

## Connect a simulator or a robot

1. Read [PROTOCOL.md](PROTOCOL.md), "Writing a backend".
2. Write an executable that answers the operations on stdin and stdout. A rig selects it with
   `"backend": {"type": "command", "argv": ["path/to/your-adapter", ...]}`.
3. Run the conformance suite against a rig that uses it:

   ```bash
   python -m robot_env_protocol.conformance --rig my-rig.json     # or: robot-env-conformance --rig ...
   ```

   ```text
   PASS  hello
   PASS  devices
   ...
   SKIP  capture: the rig has no cameras
   12 passed, 0 failed, 1 skipped
   ```

The suite checks:
- **Message shape:** against the schemas.
- **World frame:** +Y up, with the bench at y = 0.
- **Device reads:** ranges and stamps, and time advancing only on `step`.
- **IK and FK:** IK reaches, FK agrees, and the arm moves when commanded; the gripper moves too.
- **Determinism:** the same seed and requests give the same replies.
- **Refusals:** bad requests are rejected, and the backend stays usable.
- **Channel separation:** no ground truth in device replies, and claims answered with nothing.
- **`spawnPositions`:** honoured.
- **Camera calibration:** when the backend renders its own cameras.

Its own tests break a real adapter on purpose, one rule at a time, to show each check catches
what it should (`tests/test_conformance.py`).

## Tests

```bash
cd robot-env-protocol && python3 -m unittest discover -s tests    # conformance tests skip without the MuJoCo adapter
```
