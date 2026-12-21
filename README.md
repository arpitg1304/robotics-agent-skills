<h1 align="center">Robotics Agent Skills</h1>

<p align="center">
  <strong>Teach your coding agent to write, test and repair robot programs.</strong><br>
  28 robotics skills, plus a harness that traces failures in Armature and MuJoCo back to Python code.
</p>

<p align="center">
  <a href="https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml"><img src="https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml/badge.svg?branch=main" alt="Validation on main"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="Apache 2.0 license"></a>
  <a href="#robotics-knowledge-skills"><img src="https://img.shields.io/badge/skills-28-green" alt="28 skills"></a>
  <a href="https://www.aipm-registry.com/skills/arpitg1304/ros2/1.0.0"><img src="https://www.aipm-registry.com/install-with-aipm.svg" alt="Install with AIPM"></a>
</p>

<p align="center">
  <a href="#install-the-skills"><strong>Install skills</strong></a> &nbsp; · &nbsp;
  <a href="#robotics-knowledge-skills">Browse skills</a> &nbsp; · &nbsp;
  <a href="docs/assets/code-as-policy/policy-repair.mp4">Watch the repair · 50s</a> &nbsp; · &nbsp;
  <a href="#does-the-fix-still-work-when-the-blocks-move">See test results</a> &nbsp; · &nbsp;
  <a href="harness/README.md">Harness guide</a>
</p>

## Code as policy

**The gripper stopped at 36 mm. The block was 32 mm wide.** The simulated Panda left a 4 mm gap and missed the grasp. Could a coding agent find the bug and fix the grasp?

In [Armature](https://github.com/arpitg1304/armature), the robot’s policy is a Python program. It reads sensors, moves the arm and checks each action. The Robotics Agent Harness (RAH) records those checks so the agent can debug the program between trials. During a trial, the Python program runs on its own.

<p align="center">
  <a href="docs/assets/code-as-policy/policy-repair.mp4">
    <picture>
      <source media="(prefers-reduced-motion: reduce)" srcset="docs/assets/code-as-policy/policy-repair.jpg">
      <img width="848" src="docs/assets/code-as-policy/policy-repair.gif" alt="A Panda misses a block, Codex edits the Python grasp and transfer steps between runs, and the policy passes all four development layouts.">
    </picture>
  </a>
</p>

### One fix exposed the next failure

The Panda had to sort blocks of different widths into matching color zones. Its starting policy failed on **all four layouts**. The first clue was a failed `Holding` check.

1. **Fix the grasp.** Codex added a retry that closed the fingers a little further when the gripper came up empty. The Panda passed **3 of 4** layouts.
2. **Clear the other blocks.** On the last layout, the arm disturbed a block it had already placed. Codex raised the transfer path. The Panda passed **4 of 4**.

The 4× replay shows saved edits on the same four development layouts. The policy had a noisy tracker and knew the block widths.

**Replay all 12 trials** from this repository on macOS or Linux with Git, Python 3.10+ and Node.js 22+ with npm. The first run builds the pinned simulator and opens the replay in your browser. No model account required.

```sh
python3 harness/bin/rah demo repair --setup
```

[Start from a fresh checkout or run headlessly](harness/BENCH.md#replay-a-real-policy-repair)

### Does the fix still work when the blocks move?

In a separate three-block experiment, we kept the starting positions fixed during development. This time the agent used each block’s width to decide how far to close the fingers on a retry.

We froze the code. Then the evaluator shifted each block **55–90 mm** sideways, varied its depth by up to 15 mm and kept the targets in place. The agent knew the ranges in advance. It never saw the test positions before the code was frozen.

| Armature simulation | Original policy | With grasp retry |
| --- | ---: | ---: |
| Four trials on one development layout | 0/4 | **4/4** |
| Twenty unseen layouts | 0/20 | **18/20** |

In both remaining failures, the robot disturbed a block.

*Experiment note — The automated repair command was blocked, so the coding agent edited the policy directly using the development failures. The evaluator scored both versions independently.*

[Run the shifted-block experiment](harness/BENCH.md#repair-on-one-layout-and-test-shifted-pickups) · [Explore code as policy](docs/code-as-policy.md)

![The agent probes the rig, writes a Python policy, runs trials and inspects failures before verifying frozen code on new layouts. The policy reads device data while a separate evaluator checks simulator state.](docs/assets/harness-loop.svg)

## Install the skills

Run this in your robot project and choose your coding agent when prompted. The [skills CLI](https://github.com/vercel-labs/skills) supports Codex, Claude Code, Cursor and Copilot. Omit the `--skill` flags to browse all 28 skills.

```bash
npx skills add arpitg1304/robotics-agent-skills --skill ros2 --skill robotics-testing
```

Then try this in your agent’s chat.

> Use the ROS 2 and robotics testing skills to review my camera subscriber. Check whether its QoS matches the publisher, then write a test for what happens when frames stop arriving.

[Claude Code plugins and manual installation](docs/installation.md) · [Recommended bundles](docs/installation.md#recommended-bundles)

## Robotics knowledge skills

These 18 skills work independently of the simulator. They help an agent catch issues that can be hard to spot in a code review. Will the camera and subscriber agree on how to deliver frames? Can a slow disk write block the control loop? What happens if a sensor goes silent?

Each [SKILL.md](skills/ros2/SKILL.md) describes when to use the skill and gives the agent examples, failure modes and checks to apply. Some skills include deeper reference material that the agent can load as needed.

| Area | Skills | Example task |
| --- | --- | --- |
| Foundations | [Software principles](skills/robotics-software-principles/SKILL.md) · [Design patterns](skills/robotics-design-patterns/SKILL.md) · [Testing](skills/robotics-testing/SKILL.md) | Separate the control loop from logging and test it with mock hardware. |
| Middleware | [ROS 2](skills/ros2/SKILL.md) · [ROS 1](skills/ros1/SKILL.md) | Migrate a node and check message delivery during startup. |
| Perception | [Robot perception](skills/robot-perception/SKILL.md) | Calibrate a depth camera and turn depth images into point clouds. |
| Deployment | [Bringup](skills/robot-bringup/SKILL.md) · [Docker](skills/docker-ros2-development/SKILL.md) · [ROS 2 web integration](skills/ros2-web-integration/SKILL.md) · [Security](skills/robotics-security/SKILL.md) | Start services in order, monitor sensor health and limit dashboard access. |
| Robot learning | [LeRobot](skills/lerobot/SKILL.md) · [Imitation learning](skills/imitation-learning/SKILL.md) · [Reinforcement learning](skills/robot-reinforcement-learning/SKILL.md) · [Data quality](skills/robot-data-quality/SKILL.md) | Find dropped frames and timing errors before training on demonstrations. |
| Simulation | [MuJoCo](skills/mujoco/SKILL.md) · [Isaac Sim](skills/isaac-sim/SKILL.md) · [Armature authoring](skills/armature-authoring/SKILL.md) · [Robot app harness](skills/robot-app-harness/SKILL.md) | Build a workcell, run a policy and inspect the first failed check. |

### Which skills work well together?

Use one `--skill` flag per name in the [install command](#install-the-skills).

| Project | Suggested skills |
| --- | --- |
| ROS 2 application | `ros2` `robotics-software-principles` `robotics-testing` `robot-bringup` |
| Perception pipeline | `ros2` `robot-perception` `robotics-testing` `docker-ros2-development` |
| Robot dashboard | `ros2` `ros2-web-integration` `robotics-security` `robot-bringup` |
| Learning from LeRobot demonstrations | `lerobot` `imitation-learning` `robot-data-quality` `robot-app-harness` |
| Reinforcement learning in simulation | `robot-reinforcement-learning` `robotics-testing` and either `mujoco` or `isaac-sim` |

### What changes when an agent uses the skills?

We gave Claude Opus 4.6 the [same task](evals/PROMPT.md) twice. It had to build a ROS 2 package that records demonstrations during teleoperation. In the second run, we supplied five skills covering ROS 2, perception, design patterns, software principles and testing.

| Design choice | Without skills | With skills |
| --- | --- | --- |
| Startup and shutdown | Set up everything in the node constructor | Used a lifecycle node with explicit activation and cleanup |
| Message delivery | Used the same queue depth for every topic | Chose sensor QoS for cameras and joints, reliable delivery for status |
| Sensor handling | Kept only the latest message | Buffered messages in bounded queues and watched for stale data |
| Synchronization | No timestamp checks | Checked timestamp offsets and counted dropped frames |
| Recording | Wrote episodes inside the node module | Moved the writer into a separate module |

This was one self-assessed comparison. Neither package was built against ROS 2, and both had build defects. [Read the prompt, results and limitations](evals/EVAL_REPORT.md).

## Watch a Python policy in Armature

[![Armature replay showing the Panda moving blocks alongside camera frames, named steps and checks](docs/assets/code-as-policy/live-page.gif)](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/)

Open the [Panda replay](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/) and step through the transfer of three blocks. Compare the camera frames with the [Python policy](harness/examples/camera_pick_place/policy.py) as it locates, grasps and moves each block. All 28 steps pass their checks.

Now open [the same policy on an SO-101](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/). The replay jumps to the first failed check so you can see where the untuned policy runs into trouble.

<details>
<summary>Run the Panda example locally</summary>

[Install the harness](docs/code-as-policy.md#try-it) first. With Node.js 22+ and Chrome installed, run these commands from the repository root with your Python environment active.

```bash
rah setup armature
rah doctor
rah live harness/examples/camera_pick_place/policy.py --rig armature-panda-cameras --task transfer-blocks
```

Add `--step` to `rah live` to start paused and advance one step at a time.

</details>

### Try it yourself

- **Run your own experiment.** [Ask an agent to repair a policy](harness/BENCH.md#improve-a-policy-and-watch-it-in-armature) or [try the MuJoCo stacking example](docs/code-as-policy.md#stack-blocks-in-mujoco).
- **Check generalization.** Freeze the policy before testing on new layouts. [See held-out results for separate tasks](docs/code-as-policy.md#results-so-far).

<details>
<summary>Explore the 10 experimental code-as-policy skills</summary>

[Code as policy](skills/code-as-policy/SKILL.md) · [Task contracts](skills/task-contracts/SKILL.md) · [Perception](skills/policy-perception/SKILL.md) · [Motion](skills/policy-motion/SKILL.md) · [Program structure](skills/step-structured-programs/SKILL.md) · [Monitoring](skills/policy-monitoring/SKILL.md) · [Failure repair](skills/failure-repair/SKILL.md) · [Trial evaluation](skills/trial-evaluation/SKILL.md) · [Physical safety](skills/physical-safety-protocol/SKILL.md) · [Rig onboarding](skills/rig-onboarding/SKILL.md)

[Read the code-as-policy guide](docs/code-as-policy.md)

</details>

---

[Contribute a skill](CONTRIBUTING.md) · [Connect a simulator](robot-env-protocol/README.md) · [CI checks](https://github.com/arpitg1304/robotics-agent-skills/actions/workflows/validate.yml) · [Apache 2.0](LICENSE)
