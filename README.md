<div align="center">

# 🤖 Robotics Agent Skills

**A coding agent writes the robot program, runs it in simulation, and shows you every step.**<br>
Use the Robotics Agent Harness (RAH) with Armature or MuJoCo, or install any of 28 robotics skills.

[![validate](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml/badge.svg)](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
![Skills](https://img.shields.io/badge/skills-28-green)
![ROS](https://img.shields.io/badge/ROS1%20%2B%20ROS2-supported-orange)
![Simulators](https://img.shields.io/badge/sim-MuJoCo%20%2B%20ARMATURE-blueviolet)
![Agent Format](https://img.shields.io/badge/format-SKILL.md-purple)
[![Install with AIPM](https://www.aipm-registry.com/install-with-aipm.svg)](https://www.aipm-registry.com/skills/arpitg1304/ros2/1.0.0?utm_source=github&utm_medium=readme&utm_campaign=package_badge)

[Watch a replay](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/) · [Try it](#try-it) · [Code as policy](#-code-as-policy) · [Knowledge skills](#-robotics-knowledge-skills) · [Protocol](robot-env-protocol/README.md) · [Contributing](CONTRIBUTING.md)

</div>

<p align="center">
  <img src="docs/assets/code-as-policy/live-page.gif" width="880" alt="The rah live page: a simulated Franka Panda moves three blocks to their targets while the step list on the right advances through locate, approach, grasp, lift, carry, lower, release and verify, each with its checks and camera keyframes.">
</p>

> In one recorded run, a fresh Claude Code agent got a simulated Franka Panda stacking three
> blocks in 3 harness runs (about 4 minutes), scored 9/10 on held-out scenes, and wrote down its
> one failure before it ran them. [The run, with its notes and clips →](evals/code-as-policy-stack-blocks/)
> Another agent, working only from cameras, wrote
> [`camera_stack`](harness/examples/camera_stack/policy.py) in three runs: 10/10 held-out.
> These are single runs that show the loop working, not measurements of what the skills add.

### Start here

| You want to… | Go to |
| --- | --- |
| See an agent-written robot program run, without installing anything | ▶️ [Replay pages](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/), opened in the browser |
| Have your agent program a simulated robot arm | [Try it](#try-it): MuJoCo with a camera policy, no browser needed |
| Build a workcell and test a scripted task without a browser | [Run an Armature workcell](#run-an-armature-workcell) |
| Make your agent write better ROS 2, perception or LeRobot code | [Robotics knowledge skills](#-robotics-knowledge-skills) |
| Connect a simulator or a robot to agent harnesses | [robot-env-protocol](robot-env-protocol/README.md) |

### What is here

- **[Code as policy](#-code-as-policy)** *(experimental)*. Ten skills teach the method: an agent
  writes a robot's behaviour as a Python program of named, checked steps, runs it in simulation,
  and repairs it from what each step recorded. **`rah`** (Robotics Agent Harness) runs those
  programs on [MuJoCo](https://mujoco.org) or on
  [ARMATURE](https://github.com/arpitg1304/armature), a browser-native robot simulator. It scores
  every run against ground truth the program never sees, and shows every step.
- **[Robotics knowledge skills](#-robotics-knowledge-skills)** *(stable)*. 18 `SKILL.md` files
  for ROS 1 and ROS 2, perception, testing, deployment, security, robot learning and simulation.
  They make the code an agent writes have correct QoS, lifecycle handling, tests and safe shutdown.
- **[robot-env-protocol](robot-env-protocol/README.md)** *(experimental)*. The small protocol
  `rah` uses to talk to simulators, kept in its own package so any simulator or robot can connect
  to any harness. It includes a conformance suite.

The skills install as Claude Code plugins, or into any agent that reads `SKILL.md` files.

## 🧠 Code as policy

The agent is the engineer, not the controller. It writes a program that finds objects with a
camera, moves the arm through checked motion commands, and verifies each step by looking again.
The program runs on its own, with no model in the loop. Afterwards the agent reads what each
step recorded and edits the code.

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
6. **It develops on dev seeds,** the scenes it may iterate on. When they pass, the policy is
   frozen and run once on **held-out seeds**, scenes it never saw.

You can watch a run live in a browser page, pause it, or advance one step at a time. The agent
works from the recorded numbers and text.

<p align="center">
  <img src="docs/assets/harness-loop.svg" alt="The loop: probe the rig, write policy.py, run it on dev seeds, read steps.jsonl and fix one thing at a time, then verify on held-out seeds. The policy sees only devices: arm, gripper and camera. An evaluator on simulator ground truth reports goal relations, stage progress, belief checks and safety to the developer." width="900">
</p>

### Try it

Start with Python 3.10+ and Git. Run these commands in Bash or zsh.

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
python3 -m venv .venv
source .venv/bin/activate
pip install ./robot-env-protocol ./harness
```

Choose a workflow below. Each starts in the repository root with the environment active.

#### Stack blocks in MuJoCo

Run one scene with camera keyframes, then try the five development scenes. Use the ten held-out scenes once the policy is final.

```bash
rah setup mujoco
POLICY=harness/examples/camera_stack/policy.py
rah run "$POLICY" --rig mujoco-panda-cameras --task stack-blocks --seeds 1 --keyframes
rah run "$POLICY" --rig mujoco-panda-cameras --task stack-blocks
rah verify "$POLICY" --rig mujoco-panda-cameras --task stack-blocks
```

#### Run an Armature workcell

With Node.js 22+, run the four-bolt example headlessly. If you already have a built Armature checkout, set `ARMATURE_HOME` to its path and skip the clone and build.

```bash
export ARMATURE_HOME="$PWD/../armature"
git clone https://github.com/arpitg1304/armature.git "$ARMATURE_HOME"
npm ci --prefix "$ARMATURE_HOME"
npm run build --prefix "$ARMATURE_HOME"
rah author run --project "$ARMATURE_HOME/examples/fasten-bolt.json" --summary
```

Look for `result.status` equal to `succeeded`. This scripted task checks tool alignment and turns with an ideal spindle. To design your own scene, see the [Armature authoring skill](skills/armature-authoring/SKILL.md) and [project guide](harness/README.md#author-a-studio-project).

#### Watch a Python policy in Armature

With Node.js 22+ and Chrome, watch a Panda move three blocks using cameras. If you already set `ARMATURE_HOME` above, skip `rah setup armature`. Add `--step` to `rah live` to start paused.

```bash
rah setup armature
rah doctor
POLICY=harness/examples/camera_pick_place/policy.py
rah live "$POLICY" --rig armature-panda-cameras --task transfer-blocks
```

To save a replay instead, run one episode and open `http://127.0.0.1:8000/` after the server starts.

```bash
rah run harness/examples/camera_pick_place/policy.py --rig armature-panda-cameras --task transfer-blocks --seeds 1 --frames --out runs/transfer
rah export runs/transfer --out runs/my-replay
python3 -m http.server 8000 --bind 127.0.0.1 --directory runs/my-replay
```

#### Ask your agent to write a policy

To have your agent write a policy, install the skills and ask:

```text
/plugin install code-as-policy --marketplace arpitg1304/robotics-agent-skills

"Write a policy for the stack-blocks task on mujoco-panda-cameras and get it passing.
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
- **Honest iteration.** Separate dev and held-out seeds, a ledger that ties every result to a hash
  of the code that produced it, and blind runs (`--blind`) that report only what a real robot
  cell could tell you.
- **Evidence per step.** Every step's inputs, results, checks, tool state and keyframes are
  recorded, shown live, and exportable as a replay page.

One policy file runs three ways:

| Command | For | Speed |
| --- | --- | --- |
| `rah run policy.py` | Iterating: the dev seeds as a batch, episodes side by side, no window | Under a second an episode on MuJoCo; about 5 s with cameras on ARMATURE |
| `rah live policy.py` | Watching: the live page, step by step, with keyframes (ARMATURE) | Real time, or faster with `--speed` |
| `rah verify policy.py` | Accepting: the held-out seeds, once the policy is frozen | As `rah run` |

| Rig | Simulator | The policy perceives with |
| --- | --- | --- |
| `mujoco-panda-cameras`, `mujoco-so101-cameras` | MuJoCo | RGB-D cameras: `p.look("overhead")`, unlabelled segments |
| `mujoco-*-bench` | MuJoCo | An object tracker: `p.read("tracker")`, in its own mounted frame |
| `armature-*-cameras` (and `-noisy`) | ARMATURE, rendered in a headless browser | RGB-D cameras, ideal or degraded like a real sensor |
| `armature-*-bench` | ARMATURE | An object tracker |

Tasks range from three blocks in a row (`transfer-blocks`, `stack-blocks`) to scattered and
tightly packed layouts with mass and friction that vary per seed (`stack-scattered`,
`transfer-cluster`) and mixed part shapes (`transfer-mixed`). `rah list` shows them all.

The skills for it: [code-as-policy](skills/code-as-policy/SKILL.md) for writing policies and
[robot-app-harness](skills/robot-app-harness/SKILL.md) for the harness loop. Design, details and
what is not built yet: [harness/README.md](harness/README.md).

### Results so far

Each policy scored once on the ten held-out seeds:

| Policy | Written by | Task | Panda, ARMATURE | Panda, MuJoCo |
| --- | --- | --- | :---: | :---: |
| [camera_stack](harness/examples/camera_stack/policy.py) | a coding agent, from cameras, in three runs | Stack three blocks | ✅ 10/10 | ✅ 10/10 |
| [camera_pick_place](harness/examples/camera_pick_place/policy.py) | by hand | Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| [tracker_pick_place](harness/examples/tracker_pick_place/policy.py) | by hand | Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| [tracker_pick_place](harness/examples/tracker_pick_place/policy.py) | by hand | Stack three blocks | ✅ 10/10 | ✅ 10/10 |
| [The agent run above](evals/code-as-policy-stack-blocks/) | a coding agent, from a tracker | Stack three blocks | 9/10 | |

- The camera policies estimate block positions to within about 1 mm from RGB-D images.
- Run unchanged on the SO-101, the camera pick-and-place policy fails at its first step, as
  the [replay](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)
  shows. The SO-101 needs its own grasp settings.
- The same policy files, unchanged, give these results on both simulators.

These numbers show that the runtime and these programs work in simulation:
- ARMATURE uses kinematic servos and approximate collision.
- MuJoCo adds rigid-body contact, but its contact settings were chosen by measurement, not fitted
  to a real robot.

Neither is evidence about real hardware. Whether the skills make agents measurably better than
the harness skill alone is still being evaluated.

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
| [armature-authoring](skills/armature-authoring/SKILL.md) | Compose Studio scenes and tasks with JSON, fix preflight diagnostics, run headlessly and reopen the project in Studio |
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

- Real hardware: the same policy on a real SO-101, through robot-env-protocol.
- Realistic sensing beyond the noisy camera rig: detectors and segmenters instead of perfect
  segment masks, and a collision-aware planner.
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
