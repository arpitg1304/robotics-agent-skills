<div align="center">

# 🤖 Robotics Agent Skills

**Skills that make AI coding agents good at robotics,<br>and a harness where they write robot programs you can watch run, step by step.**

[![validate](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml/badge.svg)](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
![Skills](https://img.shields.io/badge/skills-27-green)
![ROS](https://img.shields.io/badge/ROS1%20%2B%20ROS2-supported-orange)
![Agent Format](https://img.shields.io/badge/format-SKILL.md-purple)
[![Install with AIPM](https://www.aipm-registry.com/install-with-aipm.svg)](https://www.aipm-registry.com/skills/arpitg1304/ros2/1.0.0?utm_source=github&utm_medium=readme&utm_campaign=package_badge)

[Code as policy](#-code-as-policy) · [Try it](#try-it) · [Knowledge skills](#-robotics-knowledge-skills) · [Install](#-install-the-skills) · [Site and replays](https://arpitg1304.github.io/robotics-agent-skills/) · [Contributing](CONTRIBUTING.md)

</div>

---

This repository has two parts:

- **[Code as policy](#-code-as-policy):** an agent writes a robot's behaviour as a program, runs
  it in simulation, and repairs it from recorded evidence. Ten skills teach the method, and the
  `rah` harness runs the programs, scores them and shows every step. *Experimental.*
- **[Robotics knowledge skills](#-robotics-knowledge-skills):** 17 `SKILL.md` files covering
  ROS 1 and ROS 2, perception, testing, deployment, security, robot learning and simulation,
  so the code an agent writes has correct QoS, lifecycle handling, tests and safe shutdown.
  *Stable.*

Both install as Claude Code plugins or with any agent that reads `SKILL.md` files.

## 🧠 Code as policy

The agent is the engineer, not the controller. It writes a program that finds objects with a
camera, moves the arm through checked motion commands, and verifies each step by looking again.
The program runs on its own, with no model in the loop. Afterwards the agent reads what each
step recorded and edits the code.

<p align="center">
  <img src="docs/assets/code-as-policy/live-page.gif" width="880" alt="The rah live page: a simulated Franka Panda moves three blocks to their targets while the step list on the right advances through locate, approach, grasp, lift, carry, lower, release and verify, each with its checks and camera keyframes.">
</p>

Recorded runs, as pages you can scrub through and inspect step by step:

- ▶️ **[Franka Panda, camera pick and place](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/)**: 28 steps, all checks passing.
- ▶️ **[SO-101, the same policy untuned](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)**: a failure, opened on the first check that did not hold.

### How it works

1. **The agent reads the task:** the instruction, the goal (such as `at(object_0, target_0)`),
   each part's size and colour, and the devices on the rig. Not the object positions.
2. **It writes a policy:** a Python program of named steps such as locate, grasp, carry and
   verify. Each step says what it expects and checks it.
3. **The policy runs on its own** against the simulator. It takes camera images, works out where
   the objects are, sends motion commands, and checks its own results.
4. **The harness records every step** (inputs, results, checks, tool state, camera keyframes)
   and scores the run against ground truth the policy never sees.
5. **The agent reads the records,** starting at the first step that failed, and changes one
   thing.
6. **When the dev seeds pass,** the policy is frozen and run once on held-out seeds.

You watch it live in a browser page, pause it, or advance one step at a time. The agent works
from the recorded numbers and text.

<p align="center">
  <img src="docs/assets/harness-loop.svg" alt="The loop: probe the rig, write policy.py, run it on dev seeds, read steps.jsonl and fix one thing at a time, then verify on held-out seeds. The policy sees only devices: arm, gripper and camera. An evaluator on simulator ground truth reports goal relations, stage progress, belief checks and safety to the developer." width="900">
</p>

### Try it

Needs Python 3.10+, git, Node.js 22+ and Chrome. The simulator is
[ARMATURE](https://github.com/arpitg1304/armature); `rah setup` fetches and builds it.

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
python3 -m venv .venv && source .venv/bin/activate
pip install ./robot-env-protocol ./harness
rah setup armature && rah doctor

POLICY=harness/examples/camera_pick_place/policy.py
RIG="--rig armature-panda-cameras --task transfer-blocks"

rah live   $POLICY $RIG           # watch the reference camera policy, step by step
rah live   $POLICY $RIG --step    # start paused; advance one step at a time
rah run    $POLICY $RIG           # the dev seeds as a fast batch, no window (about 13 s for 5)
rah verify $POLICY $RIG           # the held-out seeds
rah run    $POLICY $RIG --frames && rah export runs/<run> --out my-replay   # a replay page
```

To have your agent write a policy, install the skills and ask:

```text
/plugin install code-as-policy --marketplace arpitg1304/robotics-agent-skills

"Write a policy for the transfer-blocks task on armature-panda-cameras and get it passing.
Use the code-as-policy skill."
```

### The skills

| Stage | Skill | Covers |
| --- | --- | --- |
| Start here | [code-as-policy](skills/code-as-policy/SKILL.md) | The loop, which skill fits each stage, and the `rah` policy API |
| Before code | [task-contracts](skills/task-contracts/SKILL.md) | Goal relations, independent verifiers, unknown outcomes, development and held-out trials |
| Perceive | [policy-perception](skills/policy-perception/SKILL.md) | Segments and depth into object positions: identify by hue, back-project, estimate from the top face, "not found" as a result |
| Move | [policy-motion](skills/policy-motion/SKILL.md) | Pose-target primitives that report, grasp as a measured setting, placing the part not the tool, carrying a held object |
| Structure | [step-structured-programs](skills/step-structured-programs/SKILL.md) | Named steps that record inputs, results and checks; drivers that read from descriptors |
| Watch | [policy-monitoring](skills/policy-monitoring/SKILL.md) | A measured check per step, verifying by looking again, bounded recovery, reading a run step by step |
| Repair | [failure-repair](skills/failure-repair/SKILL.md) | Earliest failing step, object-frame geometry, perception vs motion, one change at a time |
| Evaluate | [trial-evaluation](skills/trial-evaluation/SKILL.md) | Trial budgets, Wilson intervals, paired comparisons, honest reports (with a stats script) |
| Real hardware | [physical-safety-protocol](skills/physical-safety-protocol/SKILL.md) | Consent per motion, previews with numbers, small first motions, stop first |
| Real hardware | [rig-onboarding](skills/rig-onboarding/SKILL.md) | Brief vs discovery, camera roles from images, one approved motion check, a versioned rig record |

### The harness: `rah`

`rah` is what makes the loop checkable. It is experimental.

- **Devices, not simulator state.** A policy gets an arm with controller IK, a gripper with
  contact sensing, and a camera (RGB, depth, and segments with no labels). It has to work out
  which object is which and where it is.
- **An evaluator the policy cannot see.** Success is a set of goal relations judged on
  simulator ground truth, with the gripper open and the parts at rest. Reports also score the
  policy's stated beliefs against the truth, which separates perception bugs from motion bugs.
- **Honest iteration.** Separate dev and held-out seeds, and a ledger that ties every result to
  a hash of the code that produced it.
- **Evidence per step.** Every step's inputs, results, checks, tool state and keyframes are
  recorded, shown live, and exportable as a replay page.

One policy file runs three ways, on two kinds of rig:

| Command | For | Speed |
| --- | --- | --- |
| `rah run policy.py` | Iterating: the dev seeds as a batch, episodes side by side, no window | About 1 s an episode with a tracker, 5 s with cameras |
| `rah live policy.py` | Watching: the live page, step by step, with keyframes | Real time, or faster with `--speed` |
| `rah verify policy.py` | Accepting: the held-out seeds, once the policy is frozen | As `rah run` |

| Rig | The policy perceives with | Needs a browser |
| --- | --- | --- |
| `armature-*-cameras` | RGB-D cameras: `p.look("overhead")`, unlabelled segments | Yes, headless, to render the images |
| `armature-*-bench` | An object tracker: `p.read("tracker")`, in its own mounted frame | Only for `rah live` |

The skills for it: [code-as-policy](skills/code-as-policy/SKILL.md) for writing policies and
[robot-app-harness](skills/robot-app-harness/SKILL.md) for the harness loop. An older program
format (`run(rig)` apps) still runs.

Design and what is not built yet: [harness/README.md](harness/README.md). The harness talks to
simulators through [robot-env-protocol](robot-env-protocol/README.md), a small protocol in its own
package for connecting any simulator or robot to any harness; ARMATURE and MuJoCo adapters ship
with it.

### Results so far

Reference programs written by hand through the loop, each scored on 10 held-out seeds:

| Program | Task | Franka Panda | SO-101 |
| --- | --- | :---: | :---: |
| Camera policy | Move three blocks to their targets | ✅ 10/10 | not evaluated: fails untuned |
| Tracker app (older format) | Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| Tracker app (older format) | Same, in reverse order | ✅ 9/10 | ⚠️ 4/10 |
| Tracker app (older format) | Stack three blocks | ✅ 10/10 | ❌ 0/10 |

- The camera policy estimates block positions within about 1 mm from RGB-D images. Run
  unchanged on the SO-101 it fails at its first step, which the
  [replay](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)
  shows.
- The tracker app's SO-101 failures are open problems, described in its
  [LESSONS.md](harness/examples/pick_place/LESSONS.md).
- An earlier run by an agent, with its notes and program, is in
  [evals/code-as-policy-stack-blocks](evals/code-as-policy-stack-blocks/).

These numbers show that the runtime and these programs work in simulation. ARMATURE uses
kinematic servos, approximate collision and ideal cameras, so they are not evidence about real
hardware. Whether the skills make agents measurably better than the harness skill alone is
still being evaluated.

## 📚 Robotics knowledge skills

General-purpose coding agents know ROS syntax, but they miss the details that matter in
production: QoS compatibility, deterministic startup, bounded callbacks, sensor health checks,
safe shutdown, testability. These skills supply them. Each is a directory with a `SKILL.md`
(guidance, examples and anti-patterns); newer ones keep the main file short and put depth in
`references/` files the agent loads only when needed.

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
| Writing robot behaviour as code | the `code-as-policy` plugin, plus `robot-app-harness` for the harness or `lerobot` for SO-101 hardware |

### Evidence: a ROS 2 package with and without the skills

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

## 📦 Install the skills

**Claude Code plugin.** Each group of skills is one plugin. Add the marketplace once,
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
/plugin install code-as-policy       --marketplace arpitg1304/robotics-agent-skills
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

**Where each agent looks for skills:**

<details>
<summary><b>Claude Code</b></summary>

Install the plugins from this repository's marketplace (above), or copy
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

Code as policy:

- Realistic sensing: sensor noise, real detectors and segmenters, a collision-aware planner.
- Measuring what the skills add, with repeated agent runs on tasks they were not tuned on.

Knowledge skills to add next:

- `robot-navigation` — Nav2, SLAM, localization, costmaps, planners, recovery behaviors.
- `robot-manipulation` — MoveIt2, grasp planning, planning scenes, TF, pick-and-place.
- `ros2-control` — hardware interfaces, controllers, update loops, real-time pitfalls.
- `gazebo` — Gazebo with ROS 2, sim clock, resets, sensors.
- `robot-description` — URDF, Xacro, inertials, collision meshes, robot_state_publisher.
- `robot-debugging` — ros2 doctor, rqt, tracing, rosbag replay, diagnostics.
- `robot-learning-deployment` — on-robot inference, latency budgets, async execution, model serving.
- `multi-robot-systems` — namespaces, fleets, DDS partitions, task allocation.


More on the harness: [what is not built yet](harness/README.md#not-built-yet).

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the skill format,
the validator and the review checklist.

Licensed under [Apache-2.0](LICENSE).
