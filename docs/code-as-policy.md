# Code as policy

[Replay a saved repair](../harness/BENCH.md#replay-a-real-policy-repair) · [Run a policy](#try-it) · [Browse the ten skills](#the-skills) · [See results](#results-so-far)

Ten experimental skills teach the agent to write a Python policy as a sequence of checked steps. The program reads cameras or a tracker and controls the robot during a trial. RAH scores it against simulator state and gives the agent evidence for the next edit. RAH runs policies on [Armature](https://github.com/arpitg1304/armature) and [MuJoCo](https://mujoco.org).

Recorded runs, as pages you can scrub through and inspect step by step:

- ▶️ **[Franka Panda, camera pick and place](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/)**: 28 steps, all checks passing.
- ▶️ **[SO-101, the same policy untuned](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)**: a failure, opened on the first check that did not hold.

## How it works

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
  <img src="assets/harness-loop.svg" alt="The loop: probe the rig, write policy.py, run it on dev seeds, read steps.jsonl and fix one thing at a time, then verify on held-out seeds. The policy sees only devices: arm, gripper and camera. An evaluator on simulator ground truth reports goal relations, stage progress, belief checks and safety to the developer." width="900">
</p>

## Try it

Start with Python 3.10+ and Git. Run these commands in Bash or zsh.

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
python3 -m venv .venv
source .venv/bin/activate
pip install ./robot-env-protocol ./harness
```

Choose a workflow below. Each starts in the repository root with the environment active.

### Stack blocks in MuJoCo

Run one scene with camera keyframes, then try the five development scenes. Use the ten held-out scenes once the policy is final.

```bash
rah setup mujoco
POLICY=harness/examples/camera_stack/policy.py
rah run "$POLICY" --rig mujoco-panda-cameras --task stack-blocks --seeds 1 --keyframes
rah run "$POLICY" --rig mujoco-panda-cameras --task stack-blocks
rah verify "$POLICY" --rig mujoco-panda-cameras --task stack-blocks
```

### Run an Armature workcell

With Node.js 22+, run the four-bolt example headlessly. If you already have a built Armature checkout, set `ARMATURE_HOME` to its path and skip the clone and build.

```bash
export ARMATURE_HOME="$PWD/../armature"
git clone https://github.com/arpitg1304/armature.git "$ARMATURE_HOME"
npm ci --prefix "$ARMATURE_HOME"
npm run build --prefix "$ARMATURE_HOME"
rah author run --project "$ARMATURE_HOME/examples/fasten-bolt.json" --summary
```

Look for `result.status` equal to `succeeded`. This scripted task checks tool alignment and turns with an ideal spindle. To design your own scene, see the [Armature authoring skill](../skills/armature-authoring/SKILL.md) and [project guide](../harness/README.md#author-a-studio-project).

### Watch a Python policy in Armature

[![Live Panda replay with named steps, camera frames and checks](assets/code-as-policy/live-page.gif)](https://arpitg1304.github.io/robotics-agent-skills/replays/panda-transfer-blocks/)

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

### Ask your agent to write a policy

Install the plugin in Claude Code, then ask it to write a policy.

```text
/plugin install code-as-policy --marketplace arpitg1304/robotics-agent-skills

"Write a policy for the stack-blocks task on mujoco-panda-cameras and get it passing.
Use the code-as-policy skill."
```

## The skills

| Stage | Skill | Covers |
| --- | --- | --- |
| Start here | [code-as-policy](../skills/code-as-policy/SKILL.md) | The loop, which skill fits each stage, and the `rah` policy API |
| Before code | [task-contracts](../skills/task-contracts/SKILL.md) | Goal relations, independent verifiers, unknown outcomes, development and held-out trials |
| Perceive | [policy-perception](../skills/policy-perception/SKILL.md) | Segments and depth into object positions: identify by hue, back-project, estimate from the top face, "not found" as a result |
| Move | [policy-motion](../skills/policy-motion/SKILL.md) | Pose-target primitives that report, grasp as a measured setting, placing the part not the tool, carrying a held object |
| Structure | [step-structured-programs](../skills/step-structured-programs/SKILL.md) | Named steps that record inputs, results and checks; drivers that read from descriptors |
| Watch | [policy-monitoring](../skills/policy-monitoring/SKILL.md) | A measured check per step, verifying by looking again, bounded recovery, reading a run step by step |
| Repair | [failure-repair](../skills/failure-repair/SKILL.md) | Earliest failing step, object-frame geometry, perception vs motion, one change at a time |
| Evaluate | [trial-evaluation](../skills/trial-evaluation/SKILL.md) | Trial budgets, Wilson intervals, paired comparisons, honest reports (with a stats script) |
| Real hardware | [physical-safety-protocol](../skills/physical-safety-protocol/SKILL.md) | Consent per motion, previews with numbers, small first motions, stop first |
| Real hardware | [rig-onboarding](../skills/rig-onboarding/SKILL.md) | Brief vs discovery, camera roles from images, one approved motion check, a versioned rig record |

## The Robotics Agent Harness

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

The skills for it: [code-as-policy](../skills/code-as-policy/SKILL.md) for writing policies and
[robot-app-harness](../skills/robot-app-harness/SKILL.md) for the harness loop. Design, details and
what is not built yet: [harness/README.md](../harness/README.md).

## Results so far

In a [recorded stacking experiment](../evals/code-as-policy-stack-blocks/), a fresh Claude Code agent used three harness runs, predicted its one failure before verification and scored 9/10 on held-out scenes. Another agent wrote [a camera policy](../harness/examples/camera_stack/policy.py) in three runs and scored 10/10. These individual runs illustrate the workflow. They do not isolate the effect of installing the skills.

Each policy scored once on the ten held-out seeds:

| Policy | Written by | Task | Panda, ARMATURE | Panda, MuJoCo |
| --- | --- | --- | :---: | :---: |
| [camera_stack](../harness/examples/camera_stack/policy.py) | a coding agent, from cameras, in three runs | Stack three blocks | ✅ 10/10 | ✅ 10/10 |
| [camera_pick_place](../harness/examples/camera_pick_place/policy.py) | by hand | Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| [tracker_pick_place](../harness/examples/tracker_pick_place/policy.py) | by hand | Move three blocks to their targets | ✅ 10/10 | ✅ 10/10 |
| [tracker_pick_place](../harness/examples/tracker_pick_place/policy.py) | by hand | Stack three blocks | ✅ 10/10 | ✅ 10/10 |
| [The agent run above](../evals/code-as-policy-stack-blocks/) | a coding agent, from a tracker | Stack three blocks | 9/10 | |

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
