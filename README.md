<div align="center">

# 🤖 Robotics Agent Skills

**Production-grade robotics knowledge for AI coding agents,<br>and a harness that lets an agent build robot software and prove it works.**

[![validate](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml/badge.svg)](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
![Skills](https://img.shields.io/badge/skills-27-green)
![ROS](https://img.shields.io/badge/ROS1%20%2B%20ROS2-supported-orange)
![Agent Format](https://img.shields.io/badge/format-SKILL.md-purple)

[Code as policy](#-code-as-policy) · [Site](https://arpitg1304.github.io/robotics-agent-skills/) · [Skills](#-skills) · [Agent harness](#-agent-harness-experimental) · [Evidence](#-evidence-same-prompt-with-and-without-skills) · [Using skills with your agent](#-using-skills-with-your-agent) · [Contributing](CONTRIBUTING.md)

</div>

---

General-purpose coding agents know ROS syntax, but they miss the robotics details that
matter in production: QoS compatibility, deterministic startup, bounded callbacks, sensor
health checks, safe shutdown, testability. And even with the right knowledge, an agent
cannot tell whether its robot code actually works. This repository addresses both.

| | 📚 Skills | 🔁 Agent harness |
| --- | --- | --- |
| **What** | 27 `SKILL.md` files an agent loads as context: ROS1/ROS2, perception, testing, bringup, Docker, security, robot learning, simulation, and writing robot behaviour as code policies | `rah`: runs agent-written robot programs in simulation, live and step by step or in batch, scores them on seeds they were not tuned against, and exports replays |
| **Status** | Stable | Experimental |
| **Start** | [Install](#install) as a Claude Code plugin, with `npx skills`, or with `install.sh` | [Try it](#try-it) with `pip install ./harness` |

## 🧠 Code as policy

**New:** the agent writes the robot's behaviour as an executable program, and you watch it
run step by step. The program perceives with a camera, moves through checked primitives,
verifies each step by looking again, and leaves a record the agent repairs from. The model is
the engineer, not the controller: nothing calls it while the robot moves.

<p align="center">
  <img src="docs/assets/code-as-policy/live-page.gif" width="880" alt="The rah live page: a simulated Franka Panda moves three blocks to their targets while the step list on the right advances through locate, approach, grasp, lift, carry, lower, release and verify, each with its checks and camera keyframes.">
</p>

`rah live` runs a policy online against the ARMATURE simulator and shows every step it
declares: status, inputs, results, checks, tool state and overhead keyframes before and after.
Start it paused with `--step` to advance one step at a time. Any run exports to a static replay
page:

- ▶️ **[Replay: Franka Panda, camera pick and place](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/)**: 28 steps, all checks passing.
- ▶️ **[Replay: SO-101, the same policy untuned](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)**: a failure, opened on the first check that did not hold.

```bash
/plugin install code-as-policy --marketplace arpitg1304/robotics-agent-skills    # the skills
rah live --rig armature-panda-cameras --task transfer-blocks harness/examples/camera_pick_place/policy.py
```

| Stage | Skill | Covers |
| --- | --- | --- |
| Start here | [code-as-policy](skills/code-as-policy/SKILL.md) | The loop, which skill fits each stage, and the `rah live` policy API |
| Perceive | [policy-perception](skills/policy-perception/SKILL.md) | Segments and depth into object positions: identify by hue, back-project, estimate from the top face, "not found" as a result |
| Move | [policy-motion](skills/policy-motion/SKILL.md) | Pose-target primitives that report, grasp as a measured setting, placing the part not the tool, carrying a held object |
| Structure | [step-structured-programs](skills/step-structured-programs/SKILL.md) | Named steps that record inputs, results and checks; drivers that read from descriptors |
| Watch | [policy-monitoring](skills/policy-monitoring/SKILL.md) | A measured check per step, verifying by looking again, bounded recovery, reading a run step by step |
| Repair | [failure-repair](skills/failure-repair/SKILL.md) | Earliest failing step, object-frame geometry, perception vs motion, one change at a time |
| Evaluate | [trial-evaluation](skills/trial-evaluation/SKILL.md) | Trial budgets, Wilson intervals, paired comparisons, honest reports (with a stats script) |
| Before code | [task-contracts](skills/task-contracts/SKILL.md) | Goal relations, independent verifiers, unknown outcomes, development and held-out trials |
| Real hardware | [physical-safety-protocol](skills/physical-safety-protocol/SKILL.md) | Consent per motion, previews with numbers, small first motions, stop first |
| Real hardware | [rig-onboarding](skills/rig-onboarding/SKILL.md) | Brief vs discovery, camera roles from images, one approved motion check, a versioned rig record |

On the camera rigs there is no object tracker: the policy gets RGB, depth and anonymous
segments, and has to work out which object is which and where it is. The reference policy in
[harness/examples/camera_pick_place](harness/examples/camera_pick_place/policy.py) does that
with about 1 mm of position error and passes 10/10 held-out seeds on the Panda. That shows the
runtime and one hand-written policy work in simulation; whether these skills make agents
measurably better than the harness skill alone is still being evaluated. An earlier example
run by an agent, with its notes and program, is in
[evals/code-as-policy-stack-blocks](evals/code-as-policy-stack-blocks/).

## 📚 Skills

Each skill is a directory with a `SKILL.md` (YAML frontmatter plus guidance, examples and
anti-patterns). Newer skills keep the main file short and put depth in `references/` files
the agent loads only when it needs them.

### Install

**Claude Code plugin.** Each group of skills below is one plugin. Add the marketplace once,
then install the plugins you want:

```text
/plugin marketplace add arpitg1304/robotics-agent-skills
/plugin install ros@robotics-agent-skills
```

Or install in one step (Claude Code 2.1.275+):

```text
/plugin install robotics-foundations --marketplace arpitg1304/robotics-agent-skills
/plugin install ros                  --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-perception     --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-deployment     --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-learning       --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-simulation     --marketplace arpitg1304/robotics-agent-skills
/plugin install code-as-policy     --marketplace arpitg1304/robotics-agent-skills
```

**Any agent, with the [skills CLI](https://github.com/vercel-labs/skills).** It installs
into Claude Code, Cursor, Codex, Copilot and other agents:

```bash
npx skills add arpitg1304/robotics-agent-skills                                  # choose interactively
npx skills add arpitg1304/robotics-agent-skills --skill ros2 --skill robotics-testing
```

**From a clone**, with `install.sh`:

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
./install.sh --list                                            # every available skill
./install.sh --target ../my_robot/.claude/skills               # the ROS2 application bundle
./install.sh --target ../my_robot/.claude/skills --skills all  # everything
```

**Foundations** · plugin `robotics-foundations`

| Skill | Covers |
| --- | --- |
| [robotics-software-principles](skills/robotics-software-principles/SKILL.md) | SOLID for robotics, fail-safe defaults, rate separation, composability, graceful degradation |
| [robotics-design-patterns](skills/robotics-design-patterns/SKILL.md) | Behavior trees, FSMs, HAL, safety systems, sensor fusion, control loops, sim-to-real |
| [robotics-testing](skills/robotics-testing/SKILL.md) | pytest + ROS, launch_testing, mock hardware, golden files, CI/CD |

**Middleware** · plugin `ros`

| Skill | Covers |
| --- | --- |
| [ros2](skills/ros2/SKILL.md) | rclpy, rclcpp, DDS, QoS, lifecycle nodes, components, Python launch, production checklist |
| [ros1](skills/ros1/SKILL.md) | catkin, rospy, roscpp, nodelets, tf, actionlib, launch XML, migration to ROS2 |

**Perception** · plugin `robot-perception`

| Skill | Covers |
| --- | --- |
| [robot-perception](skills/robot-perception/SKILL.md) | Cameras, LiDAR, depth, calibration, point clouds, detection, tracking, sensor fusion |

**Deployment and operations** · plugin `robot-deployment`

| Skill | Covers |
| --- | --- |
| [robot-bringup](skills/robot-bringup/SKILL.md) | systemd services, launch composition, udev rules, watchdogs, log rotation, graceful shutdown |
| [docker-ros2-development](skills/docker-ros2-development/SKILL.md) | Multi-stage Dockerfiles, compose, DDS across containers, GPU passthrough, devcontainers |
| [ros2-web-integration](skills/ros2-web-integration/SKILL.md) | rosbridge, FastAPI/Flask bridges, WebSocket streaming, REST, MJPEG/WebRTC |
| [robotics-security](skills/robotics-security/SKILL.md) | SROS2, DDS encryption, network segmentation, secrets, e-stop isolation, secure boot |

**Robot learning** · plugin `robot-learning`

| Skill | Covers |
| --- | --- |
| [lerobot](skills/lerobot/SKILL.md) | Hugging Face LeRobot: SO-101 bring-up, calibration, teleop, recording, LeRobotDataset, training and deploying policies |
| [imitation-learning](skills/imitation-learning/SKILL.md) | Demo collection, action chunking, ACT, Diffusion Policy, VLAs, honest evaluation, deployment |
| [robot-reinforcement-learning](skills/robot-reinforcement-learning/SKILL.md) | MDP and reward design, PPO/SAC, parallel sim training, sim-to-real, real-world RL, debugging |
| [robot-data-quality](skills/robot-data-quality/SKILL.md) | Episode QA, sync and frame drops, idle frames, coverage, format conversion with forge |

**Simulation and closed-loop development** · plugin `robot-simulation`

| Skill | Covers |
| --- | --- |
| [mujoco](skills/mujoco/SKILL.md) | MJCF modelling, contacts and stability, rendering, MJX and Playground, Menagerie |
| [isaac-sim](skills/isaac-sim/SKILL.md) | NVIDIA Isaac Sim and Isaac Lab: USD assets, URDF import, environments, tiled cameras, Mimic |
| [robot-app-harness](skills/robot-app-harness/SKILL.md) | The `rah` loop: probing rigs, device drivers, simulated runs, evaluator reports, held-out verification |

**Code as policy** · plugin `code-as-policy`: ten skills, described
[above](#-code-as-policy).

### Recommended bundles

Skills that work well together for common projects. Pass them to `install.sh --skills` or
to `npx skills add ... --skill`.

| Building | Skills |
| --- | --- |
| ROS2 application *(installer default)* | `ros2` `robotics-software-principles` `robotics-testing` `robot-bringup` |
| Robot perception | `ros2` `robot-perception` `robotics-testing` `docker-ros2-development` |
| Production robot | `ros2` `robot-bringup` `robotics-security` `robotics-testing` |
| Web dashboard | `ros2` `ros2-web-integration` `robotics-security` `robot-bringup` |
| ROS1 maintenance | `ros1` `robotics-software-principles` `robotics-testing` |
| Robot learning on LeRobot hardware | `lerobot` `imitation-learning` `robot-data-quality` `robot-app-harness` |
| RL in simulation | `robot-reinforcement-learning` `mujoco` or `isaac-sim` `robotics-testing` |
| An agent developing on a robot | the `code-as-policy` plugin, plus `robot-app-harness` for simulation or `lerobot` for SO-101 hardware |

## 🔁 Agent harness (experimental)

Knowledge makes an agent write better robot code. It does not tell the agent whether the
code works. The harness closes that loop: pick a **rig** (a robot plus its sensors and
actuators) and a **task**, and the agent probes the devices, writes drivers and task code,
runs them in simulation, reads what failed, and iterates until the code passes seeds it has
not tuned against.

<p align="center">
  <img src="docs/assets/harness-loop.svg" alt="The harness loop: probe the rig, write app.py, run on dev seeds, read the report and fix one thing at a time, then verify on held-out seeds. The app sees only a device bus; an evaluator on simulator ground truth reports goal relations, stage progress, belief checks and safety to the developer." width="900">
</p>

- **A device bus, not a simulator API.** The app gets an arm with controller IK, a gripper
  with contact sensing, and an object tracker that reports in its own mounted frame, below
  the control rate, with noise. Integrating the sensors is part of the job.
- **An evaluator the app cannot see.** Success is a set of goal relations such as
  `at(object_0,target_2)`. Reports give per-part stage progress, a timeline of which
  relation broke during which phase, the app's beliefs checked against ground truth, and
  safety-envelope violations.
- **Honest iteration.** Separate dev and held-out seeds, and a ledger that ties every result
  to a hash of the code that produced it.
- **Live, step by step.** `rah live` runs a policy program online in the ARMATURE studio and
  shows each step with its checks and camera keyframes; camera rigs give it RGB-D images
  instead of a tracker. `rah export` turns a run into a static replay page. See
  [Code as policy](#-code-as-policy).
- **Replay.** `rah replay` re-simulates any episode in the ARMATURE studio next to its event
  timeline.
- **An agent procedure.** The [robot-app-harness](skills/robot-app-harness/SKILL.md) skill
  teaches the agent the loop, and the [code-as-policy](skills/code-as-policy/SKILL.md)
  skills teach the method behind it on any harness.

### Try it

Needs Python 3.10+, git and Node.js 22+. The simulator backend is
[ARMATURE](https://github.com/arpitg1304/armature); `rah setup` fetches it for you.

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
python3 -m venv .venv && source .venv/bin/activate
pip install ./harness

rah setup armature        # clone the simulator and install its JS dependencies
rah doctor                # check that the backend loads
rah list                  # built-in rigs and tasks

# Run the reference app: dev seeds to iterate on, held-out seeds to accept.
rah run    --rig armature-panda-bench --task stack-blocks --app harness/examples/pick_place/app.py
rah verify --rig armature-panda-bench --task stack-blocks --app harness/examples/pick_place/app.py
rah replay runs/<run-directory>

# Or run a camera-based policy live, watching each step (needs Chrome):
rah live --rig armature-panda-cameras --task transfer-blocks harness/examples/camera_pick_place/policy.py
```

To have your agent write the app, create a workspace and ask it to use the
`robot-app-harness` skill:

```bash
rah init my_app --rig armature-panda-bench --task stack-blocks
# then: "Make my_app/app.py solve the task. Use the robot-app-harness skill."
```

### First results

A reference pick-and-place app, written through the loop, scored on 10 held-out seeds:

| Task | Franka Panda | SO-101 |
| --- | :---: | :---: |
| Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| Same, in reverse order | ✅ 9/10 | ⚠️ 4/10 |
| Stack three blocks | ✅ 10/10 | ❌ 0/10 |

The SO-101 failures are open problems, described in the app's
[LESSONS.md](harness/examples/pick_place/LESSONS.md). ARMATURE moves the arm with kinematic
servos and approximate collision, so these numbers show that the logic and sensor
integration are sound, not that the code transfers to hardware.

Design, backend protocol and what is not built yet: [harness/README.md](harness/README.md).

## 📊 Evidence: same prompt, with and without skills

The `evals/` directory runs the same ROS2 package prompt twice: once with no skills, once
with the robotics skills loaded as context.

| | Without skills | With skills |
| --- | --- | --- |
| Node architecture | Plain `rclpy.Node`; setup in constructor | Lifecycle node with configure/activate/deactivate/cleanup/shutdown |
| Sensor QoS | Default depth 10 for everything | Sensor QoS for camera/joints, reliable QoS for status |
| Sensor handling | Latest-message assignment | Thread-safe bounded buffers, drop counts, watchdogs |
| Timestamp sync | None | Sync offset checks and dropped-frame accounting |
| Tests | 0 lines | 601 lines |
| Structure | Single node module | Separate writer module, cleaner responsibilities |
| Config surface | 4 parameters | 13 parameters |

> [!NOTE]
> This is a single-task, single-run comparison, self-assessed, and neither package was built
> against a real ROS2 distribution. Treat it as an illustration of the design decisions the
> skills push toward, not as a benchmark. Caveats and the known build defects in both
> artifacts are in the [full report](evals/EVAL_REPORT.md).

## 🧩 Using skills with your agent

<details>
<summary><b>Claude Code</b></summary>

Install the plugins from this repository's marketplace (see [Install](#install)), or copy
skills into your project's `.claude/skills/` directory. Claude Code discovers each
`SKILL.md` and triggers it from the YAML `description` field.

```bash
./install.sh --target /path/to/your/robot/.claude/skills --skills ros2 robotics-testing
```

</details>

<details>
<summary><b>Autohand Code</b></summary>

Project skills live under `<project>/.autohand/skills/`; user-level skills under
`~/.autohand/skills/`.

```bash
./install.sh --target /path/to/your/robot/.autohand/skills --skills ros2 robotics-testing
```

</details>

<details>
<summary><b>Claude Projects</b></summary>

Place the skill directories in your project's `/mnt/skills/user/` directory.

</details>

<details>
<summary><b>Cursor, Copilot-style agents and custom frameworks</b></summary>

Load the relevant `SKILL.md` as system-prompt context when a task matches it:

```python
from pathlib import Path

SKILLS = {
    "ros2": "skills/ros2/SKILL.md",
    "testing": "skills/robotics-testing/SKILL.md",
    "perception": "skills/robot-perception/SKILL.md",
    "bringup": "skills/robot-bringup/SKILL.md",
    "security": "skills/robotics-security/SKILL.md",
}

def load_skill(task_description: str) -> str:
    text = task_description.lower()
    for trigger, path in SKILLS.items():
        if trigger in text:
            return Path(path).read_text()
    return ""
```

</details>

## What good skills contain

- Specific trigger descriptions, so agents know when to load them.
- Working examples, not just prose.
- Robotics failure modes: QoS mismatches, stale transforms, unsafe shutdown, blocking callbacks.
- Production defaults: bounded queues, lifecycle management, observability, tests.
- Anti-patterns that show what to avoid.

## 🗺️ Roadmap

Skills to add next:

- `robot-navigation` — Nav2, SLAM, localization, costmaps, planners, recovery behaviors.
- `robot-manipulation` — MoveIt2, grasp planning, planning scenes, TF, pick-and-place.
- `ros2-control` — hardware interfaces, controllers, update loops, real-time pitfalls.
- `gazebo` — Gazebo with ROS 2, sim clock, resets, sensors.
- `robot-description` — URDF, Xacro, inertials, collision meshes, robot_state_publisher.
- `robot-debugging` — ros2 doctor, rqt, tracing, rosbag replay, diagnostics.
- `robot-learning-deployment` — on-robot inference, latency budgets, async execution, model serving.
- `multi-robot-systems` — namespaces, fleets, DDS partitions, task allocation.

For the harness, see [what is not built yet](harness/README.md#not-built-yet).

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the skill format,
the validator and the review checklist.

Licensed under [Apache-2.0](LICENSE).
