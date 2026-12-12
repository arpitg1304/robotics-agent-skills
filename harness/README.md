# Robotics Agent Harness (`rah`)

An experimental harness that lets a coding agent write robot application software the way
it writes any other software: discover the hardware, write code, run it, read what failed,
fix it.

You pick a **rig** (a robot plus its peripherals) and describe a **task**. The agent probes
the rig, writes drivers and task code against a small device bus, runs the code in a
simulator, and iterates on an evaluator report until the task passes on seeds it has not
tuned against.

The first backend is [ARMATURE](https://github.com/arpitg1304/armature), run headlessly.

<p align="center">
  <img src="../docs/assets/harness-loop.svg" alt="The loop: probe the rig, write a policy, run it on dev seeds, read the step records, fix one thing, then verify on held-out seeds. The policy sees only devices; the evaluator works on simulator ground truth." width="900">
</p>

## Install

Requires Python 3.10+, git and Node.js 22+. `rah` depends only on
[robot-env-protocol](../robot-env-protocol/README.md), which has no dependencies of its own.

```bash
pip install ./robot-env-protocol ./harness     # from a clone of this repository, or:
pip install "robot-env-protocol @ git+https://github.com/arpitg1304/robotics-agent-skills#subdirectory=robot-env-protocol" \
            "robot-harness @ git+https://github.com/arpitg1304/robotics-agent-skills#subdirectory=harness"

rah setup armature               # clones ARMATURE into ~/.cache/robot-harness/armature,
                                 # runs npm ci, and builds the studio page (for watching,
                                 # camera rigs and replay)
rah doctor                       # confirms the backend loads
```

`rah setup armature --dir <path>` installs somewhere else (then set `ARMATURE_HOME`), and
`--no-build` skips the studio build if you only use bench rigs in batch runs. An existing checkout works
too: point `ARMATURE_HOME` at it after running `npm ci` there.

Without installing, `harness/bin/rah` runs the same CLI straight from a checkout.

### MuJoCo backend (experimental)

```bash
rah setup mujoco                 # a separate Python environment with mujoco and numpy, and the
                                 # MuJoCo Menagerie robot models, in ~/.cache/robot-harness
rah run examples/tracker_pick_place/policy.py --rig mujoco-panda-bench --task stack-blocks
```

The same backend protocol, rigs, tasks and programs run on MuJoCo rigid-body physics with
soft contacts, instead of ARMATURE's kinematic servos. `rah` itself stays free of
dependencies: the backend runs in its own environment (`RAH_MUJOCO_PYTHON` and
`MENAGERIE_HOME` override the locations). So far: the Menagerie Panda and SO-101, each on a bench
with an object tracker (`mujoco-panda-bench`, `mujoco-so101-bench`) or with an overhead and a wrist
RGB-D camera (`mujoco-so101-cameras` uses the SO-101's own wrist camera mount; the Panda's camera rig is
(`mujoco-panda-cameras`, rendered by MuJoCo itself through the protocol's `capture`, about 25 ms
a view and 0.6 s an episode), `transfer` and `stack` tasks with blocks, goal relations and
tolerances, scattered and clustered layouts with varied physics, and blind runs. The SO-101 uses
the same compact-bench layout as ARMATURE's (26 mm blocks, 60 mm apart), so tasks and programs
carry over. On the Panda the reference policies for both rigs solve `transfer-blocks` and
`stack-blocks` 10/10 unmodified. Not yet: parts other than blocks, replay and watching.

Contact parameters were set by measurement, not identified against a real robot: flat
fingertip pads the size of a Panda's, a stiff contact model (a 5 ms time constant, against
MuJoCo's default 20 ms, which let a held block creep a centimetre in a fast carry), and a jaw that
adds about 10 N of grip per millimetre past contact.

## Quick start

Rigs and tasks that ship with the package are referred to by name; `rah list` shows them and
`rah show rig|task <name>` prints one. A path to your own JSON file works anywhere a name does.
A robot program is a **policy**: one Python file that runs three ways. From the `harness/`
directory of a clone, with the reference policies:

```bash
rah list
rah probe  --rig armature-panda-cameras

# A camera rig: the policy finds the blocks from RGB-D images
rah run    examples/camera_pick_place/policy.py --rig armature-panda-cameras --task transfer-blocks
rah live   examples/camera_pick_place/policy.py --rig armature-panda-cameras --task transfer-blocks
rah verify examples/camera_pick_place/policy.py --rig armature-panda-cameras --task transfer-blocks

# A three-block tower from the camera, written by a coding agent in three development runs
rah run    examples/camera_stack/policy.py --rig armature-panda-cameras --task stack-blocks

# A bench rig: the policy reads an object tracker; no browser needed
rah run    examples/tracker_pick_place/policy.py --rig armature-panda-bench --task transfer-blocks
```

To have an agent write a policy, install the
[`code-as-policy`](../skills/code-as-policy/SKILL.md) skills and ask for the task:

```bash
rah init my_policy --rig armature-panda-cameras --task transfer-blocks
# then, in your agent: "Make my_policy/policy.py solve the task. Use the code-as-policy skill."
```

## Policies

```python
from rah import policy as p

def main(ctx):                                    # ctx.layout: goal, targets, parts
    with p.step("locate block") as s:             # a named step: marked, recorded, checkable
        view = p.look("overhead")                 # or p.read("tracker") on a bench rig
        ...
        s.check("block found", found)
    with p.step("grasp block") as s:
        r = p.close_until_contact()
        s.require("holding", r["state"]["holding"])

p.run(main)                                       # runs main, then steps until the episode ends
```

- **`rah.policy`** (standard library only) has named steps with `check` and `require`,
  perception helpers (segments, hue matching, back-projection, box fitting, mounted-sensor
  transforms) and motion primitives the harness executes (`move_to`, `gripper`,
  `close_until_contact`). API reference:
  [skills/code-as-policy/references/rah-policy-api.md](../skills/code-as-policy/references/rah-policy-api.md).
- **`rah run` and `rah verify`** run the seeds as a batch with no window, up to `--jobs`
  episodes side by side (default 4). **`rah live`** opens a page with the studio on one side
  and the steps on the other: status, inputs, results, checks, tool state and overhead
  keyframes before and after, with Run, Pause, Step and speed controls (`--step` starts paused).
- **Camera rigs** (`armature-panda-cameras`, `armature-so101-cameras`) have an overhead and a
  wrist RGB-D camera and no tracker. `look()` returns RGB, metric depth, calibration and
  class-agnostic segments whose IDs are anonymous and shuffled per episode. Object labels and
  poses in the studio's capture are stripped before the policy sees it.
- **Bench rigs** (`armature-panda-bench`, `armature-so101-bench`) have a tracker that reports in
  its own mounted frame, below the control rate, with noise.
- **Each run writes** `steps.jsonl` per episode next to the report, trace and ledger. Reports
  carry `policy_steps`, `first_failed_step` and `timing`. Keyframes are saved when watching, or
  with `--keyframes`. `rah export` turns an episode into a static replay page (`--frames` adds
  the scene animation).
- **How it works:** the policy is its own process and calls the harness over local HTTP. The
  Node bridge is the authoritative simulator and evaluator. A browser with the ARMATURE studio
  joins only when something has to be seen: a person watching, or a camera rig, whose images
  the studio renders. It re-simulates every action in step with the bridge (the simulator is
  deterministic per seed). That needs Chrome and the studio build (`rah setup armature`).

How long runs take (an M-series laptop, the reference policies, `transfer-blocks`):

| | Per episode | Five dev seeds | Ten held-out seeds |
| --- | --- | --- | --- |
| Bench rig, `rah run` (no browser) | about 1 s | 5 s | 8 s |
| Camera rig, `rah run` (headless browser) | about 5 s | 13 s | 19 s |
| `rah live` at 1x speed | real time: about 50 s | | |

The reference policies were written for the Panda. The camera policy passes 5/5 dev and 10/10
held-out seeds on `armature-panda-cameras`, with position claims within about 1 mm of ground
truth; the tracker policy passes 5/5 and 10/10 on `armature-panda-bench`. Run unchanged on the
SO-101 they fail (the tracker policy scores 0/10 held-out; the camera policy's parking pose is
out of that arm's reach, as the exported
[replay](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)
shows).

### The older app format

Before policies, a program was an app: a file defining `run(rig)` against the raw device bus
(`rig.read`, `rig.write`, `rig.call`, `rig.step`, `rig.mark`, `rig.claim`), run inside the
harness. It still works (`rah run --app examples/pick_place/app.py ...`, `rah init --app`). New
programs should be policies.

## Commands

| Command | Does |
| --- | --- |
| `rah setup armature` | Install the simulator backend |
| `rah doctor` | Check that the backend is usable |
| `rah list` | Built-in rigs and tasks |
| `rah show rig\|task <ref>` | Print a manifest as JSON |
| `rah probe --rig <ref>` | Device descriptors for a rig |
| `rah init <dir> --rig <ref> --task <ref>` | Create `policy.py` and `LESSONS.md` in a workspace |
| `rah run <program> ...` | Run a policy (or an older app) on the task's dev seeds (or `--seeds`), as a fast batch |
| `rah verify <program> ...` | Acceptance run on the held-out seeds |
| `rah live <policy.py> ...` | Watch a policy run, step by step in a live page |
| `rah export <run-dir> --out <dir>` | Write one episode of a policy run as a static replay page |
| `rah replay <run-dir>` | Re-simulate any recorded episode in the ARMATURE studio, next to its event timeline |

## How it fits together

```text
 agent ── writes ──> app.py + drivers.py
   ^                     │ run(rig)
   │                     v
   │             ┌──────────────┐   JSON lines   ┌──────────────────────────┐
 report,         │ rah runner   │ <────────────> │ backend (ARMATURE bridge)│
 trace,          │  Rig bus     │  read / write  │  devices   ── app side   │
 ledger          │  ledger      │  call / step   │  evaluator ── privileged │
   │             └──────────────┘                └──────────────────────────┘
   └──────────────────────┘
```

| Piece | What it is |
| --- | --- |
| Rig manifest (built-ins in `rah/rigs/`) | Robot, peripherals with mounting, rate and noise, and a safety envelope |
| Task (built-ins in `rah/tasks/`) | Instruction, scene, optional goal relations, dev and held-out seeds |
| App | Python file defining `run(rig)`; all it can touch is the device bus |
| Backend | A process that owns the world, the devices and the evaluator |
| Report | Per-episode outcome, stage progress, goal relations, relation timeline, belief checks |
| Replay (`rah replay`) | The recorded episode re-simulated in the ARMATURE studio with the event timeline |
| Ledger (`runs/ledger.jsonl`) | Append-only record tying each result to a digest of the app source |

### What the app sees

`rig.devices` describes every device: units, limits, rates, frames, mounting transforms and
services. On the ARMATURE rigs those are an arm (joint-position interface plus controller
IK), a gripper with contact detection, and an object tracker. The tracker reports in its own
mounted frame, below the control rate, with noise, so using it is a real integration step.

`rig.task["layout"]` is the public description of the job: goal relations, target positions
and part dimensions, the kind of thing a cell drawing provides.

### What the app does not see

The evaluator runs in the backend on simulator ground truth and reports to the developer:

- **Goal relations.** Success is a set of relations such as `at(object_0,target_2)` or
  `on(object_2,object_1)` holding with the gripper open and the parts at rest. A task can
  define its own; otherwise ARMATURE's built-in criterion applies.
- **Stage progress.** Each part is grasped, lifted and placed. A failed run still tells you
  how far it got.
- **Relation timeline.** When each relation became true or false, and during which phase
  (`rig.mark`).
- **Belief checks.** The app states what it believes from its sensors (`rig.claim`); the
  report scores that against ground truth, which separates perception bugs from motion bugs.
- **Safety.** The tool leaving the rig's workspace ends the episode.
- **Ending.** The episode ends the moment the goal holds with the gripper open and the parts at
  rest, or on the step budget. An app must keep stepping until then; one that returns first
  has not succeeded, and if every goal relation already held, the report says
  `returned_early` (with the evaluator's own label kept as `evaluator_outcome`).

The app and the evaluator share a process boundary but not a sandbox: the separation is
enforced by the API, and by the agent's instructions, not by isolation.

### Replay

Every episode records the action sent on each control tick. `rah replay` serves a viewer
that loads the ARMATURE studio and steps it with those actions, alongside the phase marks
and the relation timeline; clicking an event jumps to one second before it. The simulator is
deterministic per seed, so this is a re-simulation, and the viewer checks it against the
recorded object positions and says so if they diverge. For tasks with their own goal the
studio may end the episode by its built-in rule before the recording does; the viewer
reports that too.

### Task files

A task is a JSON file: `name`, `instruction`, `scene`, optional `goal` and `tolerance`, and
`seeds`. `scene` is passed to ARMATURE (`task`, `object`, `objectCount`, `randomize`,
`maxSteps`, `friction`, `mass`, ...), plus two settings the harness expands per seed, so the
same seed always gives the same scene:

| Setting | What it does |
| --- | --- |
| `spawn: {kind: "scatter", region, min_gap_m, clear_of_targets_m}` | Parts start at random positions inside `region` (per robot: `{"panda": {"x": [lo, hi], "z": [lo, hi]}}`), at least `min_gap_m` apart edge to edge and `clear_of_targets_m` from every target |
| `spawn: {kind: "cluster", region, gap_m: [lo, hi], clear_of_targets_m}` | Parts start packed together: each next to another along x or z with an edge gap in `gap_m`, so an open jaw can hit a neighbour |
| `vary: {friction: [lo, hi], padFriction: [lo, hi], mass: [lo, hi]}` | Surface friction, finger-pad friction and part mass drawn per seed |
| `tolerance: {at_m, on_lateral_m, on_vertical_m}` (top level) | How close counts as placed. Defaults: 18 mm for `at`; for `on`, 8 mm vertically and half the lower part's grip width laterally. Published to the program in `layout.tolerance`. Camera rigs and watched runs mirror the ARMATURE studio, which ends an episode by its own 18 mm rule, so they refuse an `at_m` below 18 mm |

A camera rig can degrade its sensor with `peripherals.cameras.noise`: `depth_sigma_m`,
`depth_sigma_per_m2` (noise growing with range), `depth_bias_m` (an offset shared by one
capture), `dropout`, `edge_dropout` (holes on depth edges), `segment_edge_px` (ragged
segment boundaries) and `segment_miss` (object pixels left as background). The noise is
drawn per seed and per capture. `armature-panda-cameras-noisy` uses it.

### Blind runs

In simulation the evaluator knows where every part is, and a developer who reads that can fit
a program to ground truth that a real cell never reports. `rah run --blind` and
`rah verify --blind` give the developer only what hardware would: success, steps, the last
step entered, errors and safety stops, the program's own logs and the robot's own readings.
Goal errors, stage progress, the relation timeline, belief scores, object positions and
replays go to `runs/.sealed/<run>/` for whoever judges the result.

### Dev and held-out seeds

`rah run` uses a task's dev seeds and is what the agent iterates against. `rah verify` uses
the held-out seeds and is the acceptance gate. Nothing stops an agent passing held-out seeds
to `rah run`; the skill tells it not to, and the ledger records the split of every run.

## Reference results

`examples/pick_place` was written through the loop above. Measured on this checkout, ten
held-out seeds each:

| Rig | Task | Dev seeds | Held-out seeds |
| --- | --- | --- | --- |
| Panda | `transfer-blocks` | 5/5 | 10/10 |
| Panda | `transfer-crossed` | 5/5 | 9/10 |
| Panda | `stack-blocks` | 4/5 | 10/10 |
| SO-101 | `transfer-blocks` | 5/5 | 10/10 |
| SO-101 | `transfer-crossed` | 3/5 | 4/10 |
| SO-101 | `stack-blocks` | 0/5 | 0/10 |

The SO-101 failures are real and unsolved: on its compact bench the parts sit 40 mm apart,
so the open jaw knocks parts that are already placed, and a held part creeps in the jaw
while it is carried. They are left in as open problems for an agent to work on; see
[examples/pick_place/LESSONS.md](examples/pick_place/LESSONS.md).

These numbers describe this simulator. ARMATURE moves the arm with velocity-limited
kinematic servos and approximate collision proxies; it is not a validated dynamics model,
and nothing here is evidence that the code transfers to hardware.

## Backend protocol

`rah` talks to simulators through [robot-env-protocol](../robot-env-protocol/README.md), a small
JSON-lines protocol kept in its own package so any simulator or robot can connect to any harness.
It has a device channel, which is all a program sees, and a separate evaluator channel with
ground truth for scoring. The specification is
[robot-env-protocol/PROTOCOL.md](../robot-env-protocol/PROTOCOL.md); the ARMATURE and MuJoCo
adapters live there too.

On top of the protocol, `rah` adds:
- rigs and tasks;
- scene expansion (`spawn`, `vary`), so a seed gives the same scene on every backend;
- camera privacy and noise;
- blind runs, the policy runtime, reports and ledgers.

To connect another simulator, a ROS 2 graph or hardware, write an adapter, point a rig at it
with `"backend": {"type": "command", "argv": [...]}`, and check it:

```bash
rah conformance --rig my-rig.json
```

## Tests

```bash
cd harness && python3 -m unittest discover -s tests     # backend tests skip if a backend is not installed
```

[TESTING.md](TESTING.md) walks through the main features by hand, with the expected result of
each step.

## Licensing

The harness is Apache-2.0 like the rest of this repository. ARMATURE is GPL-3.0-only. The
bridge loads it at run time from your own checkout; no ARMATURE code is included here.

## Not built yet

- **Realistic sensing.** The cameras are ideal: no noise, perfect segmentation. Real
  detectors and segmenters, sensor noise and a collision-aware planner are not included.
- **Robustness sweeps.** Friction, mass and sensor-noise variation as a second gate.
- **More goal relations and tasks.** Insertion, sorting, containment.
- **Parallel agents.** One simulator process per worktree, results merged through git.
- **Hardware backends.** A real rig additionally needs automatic reset and learned or
  scripted verification, which the simulator gives away for free.
