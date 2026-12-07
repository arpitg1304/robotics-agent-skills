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
  <img src="../docs/assets/harness-loop.svg" alt="The harness loop: probe, write, run on dev seeds, read the report, fix one thing, then verify on held-out seeds. The app sees only the device bus; the evaluator works on simulator ground truth." width="900">
</p>

## Install

Requires Python 3.10+, git and Node.js 22+. The package itself has no Python dependencies.

```bash
pip install ./harness            # from a clone of this repository, or:
pip install "git+https://github.com/arpitg1304/robotics-agent-skills#subdirectory=harness"

rah setup armature               # clones ARMATURE into ~/.cache/robot-harness/armature,
                                 # runs npm ci, and builds the studio page used by replay
rah doctor                       # confirms the backend loads
```

`rah setup armature --dir <path>` installs somewhere else (then set `ARMATURE_HOME`), and
`--no-build` skips the studio build if you do not need replay. An existing checkout works
too: point `ARMATURE_HOME` at it after running `npm ci` there.

Without installing, `harness/bin/rah` runs the same CLI straight from a checkout.

## Quick start

Rigs and tasks that ship with the package are referred to by name; `rah list` shows them and
`rah show rig|task <name>` prints one. A path to your own JSON file works anywhere a name does.
From the `harness/` directory of a clone, with the reference app:

```bash
rah list
rah probe  --rig armature-panda-bench
rah run    --rig armature-panda-bench --task transfer-blocks --app examples/pick_place/app.py
rah verify --rig armature-panda-bench --task transfer-blocks --app examples/pick_place/app.py
```

Watch any episode from a run in the ARMATURE studio:

```bash
rah replay runs/<run-directory>            # first failed episode, or --seed N
```

To have an agent write the app instead, install the
[`robot-app-harness`](../skills/robot-app-harness/SKILL.md) skill and ask for the task:

```bash
rah init my_app --rig armature-panda-bench --task stack-blocks
# then, in your agent: "Make my_app/app.py solve the task. Use the robot-app-harness skill."
```

## Live policies: `rah live`

`rah run` executes an app inside the harness against a device bus with a tracker. `rah live`
runs a **policy program** as its own process, online, against the ARMATURE studio in a real
browser, and shows it step by step:

```bash
rah live --rig armature-panda-cameras --task transfer-blocks examples/camera_pick_place/policy.py
rah live ... --step policy.py                          # start paused; the page's Step button advances one step
rah live ... --headless --speed 0 --close policy.py    # batch: dev seeds, no window
rah live ... --split held_out --headless --speed 0 --close policy.py
rah live ... --frames --headless --close policy.py && rah export runs/<run> --out replay/   # a static replay page
```

- **Camera rigs** (`armature-panda-cameras`, `armature-so101-cameras`) have an overhead and a
  wrist RGB-D camera and no tracker. `look()` returns RGB, metric depth, calibration and
  class-agnostic segments whose IDs are anonymous and shuffled per episode. Object labels and
  poses in the studio's capture are stripped before the policy sees it.
- **A policy** uses `rah.policy` (standard library only): named steps with checks
  (`with p.step("grasp") as s: ... s.require("holding", ...)`), perception helpers
  (segments, hue matching, back-projection, box fitting) and motion primitives executed by the
  harness (`move_to`, `gripper`, `close_until_contact`). API reference:
  [skills/code-as-policy/references/rah-policy-api.md](../skills/code-as-policy/references/rah-policy-api.md).
- **The live page** has the studio on one side and the steps on the other: status, inputs,
  results, checks, tool state and overhead keyframes before and after, with points the policy
  chose to draw. Run, Pause, Step and speed controls.
- **Each run writes** `steps.jsonl` and keyframes per episode next to the usual report, trace
  and ledger; reports gain `policy_steps` and `first_failed_step`.
- **How it works:** the Node bridge stays the authoritative simulator and evaluator. The
  browser studio re-simulates every action in step with it (the simulator is deterministic per
  seed), which gives live rendering and camera captures. Needs Chrome and the studio build
  (`rah setup armature` builds it).

The reference policy passes 5/5 dev and 10/10 held-out seeds on `armature-panda-cameras` /
`transfer-blocks`, with position claims within about 1 mm of ground truth. It was written for
the Panda: run unchanged on the SO-101 it fails at its first step (its parking pose is out of
that arm's reach), which the exported
[replay](https://arpitg1304.github.io/robotics-agent-skills/replays/so101-transfer-blocks-untuned/)
shows.

## Commands

| Command | Does |
| --- | --- |
| `rah setup armature` | Install the simulator backend |
| `rah doctor` | Check that the backend is usable |
| `rah list` | Built-in rigs and tasks |
| `rah show rig\|task <ref>` | Print a manifest as JSON |
| `rah probe --rig <ref>` | Device descriptors for a rig |
| `rah init <dir> --rig <ref> --task <ref>` | Create `app.py` and `LESSONS.md` in a workspace |
| `rah run ...` | Run an app on the task's dev seeds (or `--seeds`) |
| `rah verify ...` | Acceptance run on the held-out seeds |
| `rah live <policy.py> ...` | Run a policy program online, step by step in a live page |
| `rah export <run-dir> --out <dir>` | Write one episode of a live run as a static replay page |
| `rah replay <run-dir>` | Re-simulate an episode in the ARMATURE studio |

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

A backend is any executable that reads one JSON request per line on stdin and writes one
JSON response per line on stdout: `{"ok": true, "result": {...}}` or
`{"ok": false, "error": "..."}`.

| `op` | Fields | Result |
| --- | --- | --- |
| `hello` | | `protocol`, backend name and version, fidelity statement |
| `configure` | `rig` | `devices`, `safety` |
| `reset` | `scene`, `goal`, `seed` | public episode context (`layout`, `step_budget`) |
| `read` | `device` | latest sample with `stamp` |
| `write` | `device`, `command` | |
| `call` | `device`, `method`, `params` | service result |
| `step` | `n` | `step`, `stamp`, `done` |
| `mark` | `label` | |
| `claim` | `kind`, ... | (scored, nothing returned) |
| `finish` | | `report`, `trace`, optional `replay` |

Point a rig at another implementation with `"backend": {"type": "command", "argv": [...]}`.
That is the route to other simulators, a ROS 2 graph, or hardware.

## Tests

```bash
cd harness && python3 -m unittest discover -s tests     # backend tests skip if ARMATURE is not found
```

## Licensing

The harness is Apache-2.0 like the rest of this repository. ARMATURE is GPL-3.0-only. The
bridge loads it at run time from your own checkout; no ARMATURE code is included here.

## Not built yet

- **Realistic sensing.** `rah live` cameras are ideal: no noise, perfect segmentation. Real
  detectors and segmenters, sensor noise and a collision-aware planner are not included.
- **Faster live runs.** The browser mirror makes a live episode take tens of seconds; episodes
  run one at a time.
- **Robustness sweeps.** Friction, mass and sensor-noise variation as a second gate.
- **More goal relations and tasks.** Insertion, sorting, containment.
- **Parallel agents.** One simulator process per worktree, results merged through git.
- **Hardware backends.** A real rig additionally needs automatic reset and learned or
  scripted verification, which the simulator gives away for free.
