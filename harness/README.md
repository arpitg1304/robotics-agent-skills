# Robotics Agent Harness (`rah`)

[Replay a real policy repair](BENCH.md#replay-a-real-policy-repair) ·
[Generate a tracker policy from a Pilot recording](BENCH.md#derive-a-tracker-policy-from-a-pilot-demonstration)

An experimental harness that lets a coding agent write robot programs the way it writes any
other software: probe the rig, write code, run it, read what failed, fix it.

You pick a **rig** (a robot plus its peripherals) and a **task**. The agent probes the rig and
writes a **policy**: a Python program of named, checked steps against a small device bus. It runs
the policy in simulation and iterates on what each step recorded. It stops when the task passes
on dev seeds, then runs the policy once on held-out seeds it has not tuned against.

Two simulators run it: [MuJoCo](https://mujoco.org) and
[ARMATURE](https://github.com/arpitg1304/armature), a browser-native robot simulator. They talk
to `rah` through [robot-env-protocol](../robot-env-protocol/README.md). Real hardware is not
supported yet.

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
`MENAGERIE_HOME` override the locations).

What works so far:
- **Rigs:** the Menagerie Panda and SO-101, each on a bench with an object tracker
  (`mujoco-panda-bench`, `mujoco-so101-bench`) or with an overhead and a wrist RGB-D camera
  (`mujoco-panda-cameras`, `mujoco-so101-cameras`).
- **Cameras:** MuJoCo renders them itself through the protocol's `capture`, about 25 ms a view
  and under a second an episode. The SO-101 rig uses the arm's own wrist camera mount.
- **Tasks:** `transfer` and `stack` with blocks, goal relations and tolerances, scattered and
  clustered layouts with varied physics, and blind runs. The SO-101 uses
the same compact-bench layout as ARMATURE's (26 mm blocks, 60 mm apart), so tasks and programs
carry over. On the Panda the reference policies for both rigs solve `transfer-blocks` and
`stack-blocks` 10/10 unmodified. Only block tasks are supported.

### Watch a native MuJoCo run

Build the sibling ARMATURE checkout with `npm run build` and set `ARMATURE_HOME` if needed. Run from the harness directory.

```sh
bin/rah live examples/tracker_pick_place/policy.py --rig mujoco-panda-bench --task stack-matched --seeds 1
bin/rah live examples/camera_stack/policy.py --rig mujoco-panda-cameras --task stack-blocks --seeds 1 --headless --frames --speed 0 --out runs/native-view
```

The automatically opened viewer receives full MuJoCo snapshots directly. Drag the timeline to review up to 1,800 recent states. **Return to live** catches up to the latest state. Seeking leaves the policy and native integration untouched. A page reload restores the most recently acknowledged snapshot, with history starting over. The viewer counts skipped ticks and can resume from a complete state. Camera rigs add overhead and wrist perspectives. The 3D views use Studio meshes and lighting. Policy images and keyframes still come from native MuJoCo. During motion those sensor readings and the existing TCP readout can lag the displayed integrated pose by one physics substep (about 2.1 ms).

Use `--frames` with `rah export` for static scene animation. Add `--inspect` to save a full-state timeline for offline review. Plain headless MuJoCo runs require no browser and request no display states.

Contact parameters were set by measurement, not identified against a real robot: flat
fingertip pads the size of a Panda's, a stiff contact model (a 5 ms time constant, against
MuJoCo's default 20 ms, which let a held block creep a centimetre in a fast carry), and a jaw that
adds about 10 N of grip per millimetre past contact.

### Inspect a native MuJoCo episode offline

With Studio built as above, run these commands from the harness directory. The first command reproduces a slip and exits with status 1. Run the second command even when the policy fails.

```sh
bin/rah run examples/tracker_pick_place/policy.py --rig mujoco-panda-bench --task stack-scattered --seeds 6 --out runs/scattered --inspect
bin/rah inspect runs/scattered --seed 6
```

Open `runs/.sealed/scattered/episode-6.inspection.html` locally. The adjacent JSON contains the evaluator frames, marks, findings and uncertainty notes. Keep both files private. They include ground truth even for blind runs. The separate directory keeps them outside the served run tree. Use filesystem isolation for untrusted code that could read sibling directories.

Use `--inspect` with native MuJoCo policies on `run`, `verify` or `live`. It records tick zero and every 30 Hz state. Rebuilding the HTML from JSON requires no policy rerun. The timeline opens at the closed-gripper contact loss with the largest subsequent drop, or at the last tick if none occurred. Scrub across the event to compare the requested joints, servo setpoints, motion, object pose and jaw loads.

- A hold requires contact on both jaws. Slip measures displacement of the block centre in the hand frame since acquisition, including any rolling or compliance. Drop uses up to 15 following ticks and stops at reacquisition. These signals cannot establish the cause of a failure.
- Poses are integrated. Forces and torques sample the final solver substep, about 2.1 ms earlier. They are uncalibrated.
- **Policy RGB** shows a PNG returned to the policy at that tick. Encoded samples have a 32 MiB episode budget. Check `omittedCaptures` for skipped images. **Reconstructed** views use Studio geometry and recorded camera poses, including on tracker-only rigs.

### Matched runs across simulators

Use the same Panda policy, tracker and development seeds to compare the two engines.

```bash
rah run examples/tracker_pick_place/policy.py --rig armature-panda-bench --task stack-matched --seeds 1 2 3 --out runs/pair-armature
rah run examples/tracker_pick_place/policy.py --rig mujoco-panda-bench --task stack-matched --seeds 1 2 3 --out runs/pair-mujoco
```

Compare `episodes[].resolved_scene.matched.sha256` for each seed in the two full `report.json` files.
Equal hashes identify the same requested scene and tracker settings. Inspect `resolved_scene` for
the individual masses, spawn positions, targets, friction settings and random streams. The public
policy context and blind report omit this manifest. Settling, contact response and rendered images
can still differ. The task needs updated adapters and an ARMATURE build with matched scene support.

For custom Panda or SO-101 block stacking and transfer tasks, add `"matched": true` inside
`scene`. Existing tasks keep their original randomization. See the
[protocol](../robot-env-protocol/PROTOCOL.md) for the supported fields.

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

## Score a policy on mixed-width sorting

[Armature Bench](BENCH.md) runs a restricted Python policy on procedurally generated Panda workcells. Use `rah bench list` to discover tasks and `rah bench describe mixed-width-v1` to read the observation and scoring contract. Development runs return per-scene evidence. Operator verification uses fresh, reference-screened layouts and reports aggregate results.

## Author a Studio project

`rah author` builds ARMATURE Studio v1 projects and tests their scripted stages with Cannon in
a fresh Node process. You can work from an empty bench or a project exported by Studio. It
requires a checkout with `dist/armature-experiment.mjs`. Run `npm ci` and `npm run build` in
ARMATURE, then select that checkout with `ARMATURE_HOME` or `--armature PATH`. In a clone of
this repository you can use `harness/bin/rah` for `rah`.

For a ready-made scripted run, use the matching ARMATURE checkout's four-bolt example.

```sh
rah author run --project "$ARMATURE_HOME/examples/fasten-bolt.json" --summary
```

Inspect `result.fastening.tighten.holes` for six turns and zero remaining gap at each site. The result measures an ideal spindle and tool alignment. The Python placement evaluator does not score fastening. See the [Studio authoring skill](../skills/armature-authoring/SKILL.md#industrial-assembly) for M6 screws and tray loading.

Try the [agent skill and six-stage transfer example](../skills/armature-authoring/SKILL.md)
to build `bench/project.json`. From that workspace, use a fresh directory for each output.

```sh
rah author inspect --project bench/project.json --summary
rah author validate --project bench/project.json
rah author preview --project bench/project.json --seed 4
rah author run --project bench/project.json --seed 4 --max-steps 1800 --out trial
rah author export --project trial/project.json --out share
```

Open `share/project.json` with **Open project** in the Composer. After a human edit, export
the new draft, inspect its revision, then use the same seed, contact model and tick budget
to compare results. Keep the original project for comparison.

### Studio policy editor

For the restricted editor, start `npm run studio` from a sibling ARMATURE checkout and
open **Python policy** in the Agent workspace. The companion invokes
`rah/studio_policy.py` as a one-shot interpreter for approved Panda tracker trials.
It uses RAH devices and the placement-v1 evaluator. **Compare** runs the starter
and draft on matched tracker seeds. Each trial starts a fresh worker, enforces a
tracker read limit and returns a compact score without playback frames. Blind
verification exposes aggregate scores only. Full Python, camera policies and
live playback remain available through the trusted CLI below. Always inspect an
exported draft before executing it with the CLI.

### Run a Python policy on a Composer export

Use `--task` with the **exported project JSON**. The following commands assume sibling
checkouts, a current ARMATURE build and a shell in `robotics-agent-skills/harness`.
Run trusted Python only. Policies execute locally with your user permissions.

```sh
export ARMATURE_HOME="$(cd ../../ARMATURE && pwd)"
project="$ARMATURE_HOME/examples/missed-grasp.json"
bin/rah run examples/tracker_pick_place/policy.py --rig armature-panda-bench --task "$project"
bin/rah live examples/tracker_pick_place/policy.py --rig armature-panda-bench --task "$project"
```

Compare with `bin/rah author run --project "$project" --summary`. The scripted baseline
fails at tick 31 because the grasp stage times out. The Python controller drives the arm
through the rig and can continue beyond that timeout. It has a separate 3,600-tick budget.
Its **placement-v1** objective measures the final state. It does not require a particular
path, grasp, lift, stage order or return home. A part already in its zone can pass.
These two runs answer different questions.

- Use ARMATURE and a matching robot. Each pickPlace block must have a distinct part, a zone,
  matching stages and one release. Other skills, insertion pegs as goals and goal overrides
  are rejected. The policy uses devices from the selected rig.
- Read `ctx.layout` for goal relations, tolerances, scaled dimensions, and the mapping from
  device IDs to `studio_id`. Sense starting locations through the tracker or another device.
  Goal positions are object centres. Each goal uses its release position and angle tolerances.
- The evaluator checks footprint, pose, linear and angular speed, and gripper release for
  15 consecutive ticks. Moving a protected distractor more than 15 mm fails the episode.
  Find the revision, objective and individual measurements under `episodes[].studio` in
  the full report. Blind reports omit those details.
- The default development seed comes from the project. Explicit seeds can change tracker
  noise. They leave authored poses and masses fixed. Projects supply no held-out split.

### Use cameras saved by Composer

In Studio, configure Cameras, click **Save cameras to project** in Scene Composer and
export the project. To try the included calibration, run from the harness directory.

```sh
export ARMATURE_HOME="$(cd ../../ARMATURE && pwd)"
bin/rah live examples/camera_pick_place/policy.py --rig armature-panda-cameras --task "$ARMATURE_HOME/examples/camera-transfer.json"
```

A camera rig exposes the intersection of its allowed names and enabled project cameras.
The project supplies resolution, pose, clipping planes, exposure adjustment and vertical FOV.
The rig supplies noise. A tracker-only rig gains no cameras. A camera rig with no matching
view fails before launching the policy. Without a saved calibration the rig defaults apply.

Read `ctx.devices` for mount and actuator limits. Call `p.look("overhead")` or
`p.look("wrist")` to get a synchronized image, depth, anonymous segments, intrinsics and
the current optical transform. A wrist transform changes with arm motion. The example uses
part colors from the exported project and a public target position. Its ideal segmentation
is a simulator aid. Test sensor degradation separately with `armature-panda-cameras-noisy`.

### Request and response

Each invocation reads one JSON object and writes a single response. For example,
`echo '{"op":"inspect"}' | rah author` creates a new empty Panda project. Use `--request FILE`
to read JSON from disk. When an operation is on the command line, `patch` reads the edit
object from stdin by default. For other operations use `--request -` to merge stdin fields.
Provide each field once. `--project FILE` supplies `project`, `--seed N` supplies `seed` and
`--max-steps N` supplies `maxSteps`. Use `contactModel` in the JSON to select `legacy`
(default) or `coupled` (kinematic only). Studio compositions support `--backend cannon` (the default).

| Operation | Inputs and evidence |
| --- | --- |
| `catalog` | Reads supported robot, entity, skill, limit and operation data. |
| `inspect` | Returns a detached project and revision. Omit the project to start a new bench. |
| `validate` | Checks the executable project structure and task references. |
| `patch` | Receives the project, inspected revision and ordered operations. Returns a detached candidate and diff. Reinspect after stale edits. |
| `preview` | Checks the initial scene and returns diagnostics and possible repair operations. Review and patch explicitly. |
| `run` | Runs preflight, then executes the stages on a clean reset when no blocking errors remain. Check `result.status`, stage results and events. |
| `export` | Returns the portable project and manifest. |

To check an edit in one call, save its `revision` and `operations` together in `edit.json`.
Run `rah author preview --project bench/project.json --request edit.json --out candidate`.
For an authorized rollout, substitute `run` for `preview` and choose a new output directory.
Both forms check the source revision, build the edited project in memory and evaluate that
candidate. The reply includes `baseRevision` for the input and `revision` for the candidate.
Keep using the original revision for independent variants of the same baseline.

`--summary` substitutes a read-only `projectIndex` for the returned project, omitting embedded
file data and collider arrays. Use the original file with `--project` for subsequent edits.
`--out NEW_DIR` saves `report.json` and each available artifact in a separate JSON file,
including `project.json`, `manifest.json`, `result.json`, `diagnostics.json` and `repairs.json`.
The response includes artifact paths and omits the full project. The manifest records the
engine, robot, physics and contact modes, seed, tick budget and SHA-256 hashes of the project,
model, assets, simulator source and run configuration. Run overrides stay in the manifest. They do not rewrite the input project.

Exit 0 means success. Exit 1 indicates a rejected edit, validation error, blocking diagnostic
or failed simulation. Inspect the JSON evidence in either case. Exit 2 covers malformed
requests, unsupported backends, I/O errors and timeouts (`--timeout` defaults to 120 wall-clock
seconds). Interrupting an active job with Ctrl+C exits 130. A timeout or interruption during
execution publishes no partial output directory. The tick budget ranges from 1 to 24,000.

Authoring exposes evaluator evidence, including exact object locations. Keep its artifacts out
of policy inputs and blind trial workspaces. Use `rah run` and `rah verify` for policy scoring.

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
  selected backend runs physics and evaluation. The browser advances ARMATURE actions deterministically
  or displays timestamped MuJoCo snapshots. Watching and Studio camera rendering need Chrome and
  the Studio build (`rah setup armature`).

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
| [`rah author`](#author-a-studio-project) | Create, patch, preview, execute and export Studio projects with JSON |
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
 agent ── writes ──> policy.py (named steps, rah.policy)
   ^                     │ primitives: look, move_to, close_until_contact, ...
   │                     v
   │             ┌──────────────┐   robot-env-protocol   ┌───────────────────────────────┐
 report,         │ rah runtime  │ <────────────────────> │ backend: MuJoCo or ARMATURE   │
 steps,          │  Rig bus     │   read / write / call  │  devices   ── device channel  │
 ledger          │  ledger      │   step / capture       │  evaluator ── privileged      │
   │             └──────────────┘                        └───────────────────────────────┘
   └──────────────────────┘
```

| Piece | What it is |
| --- | --- |
| Rig manifest (built-ins in `rah/rigs/`) | Robot, peripherals with mounting, rate and noise, and a safety envelope |
| Task (built-ins in `rah/tasks/`) | Instruction, scene, optional goal relations, dev and held-out seeds |
| Policy | Python program of named steps using `rah.policy`; all it can touch is the device bus (an older app format defining `run(rig)` also runs) |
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
| `tolerance: {at_m, on_lateral_m, on_vertical_m}` (top level) | How close counts as placed. Defaults: 18 mm for `at`; for `on`, 8 mm vertically and half the lower part's grip width laterally. Published to the program in `layout.tolerance`. ARMATURE action mirrors enforce a minimum of 18 mm for `at_m`. Native MuJoCo state viewing supports tighter tolerances |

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

Policies, scored once on ten held-out seeds, with the same unchanged files on both simulators:

| Policy | Rig | Task | ARMATURE | MuJoCo |
| --- | --- | --- | :---: | :---: |
| `examples/camera_stack` (written by a coding agent) | Panda cameras | `stack-blocks` | 10/10 | 10/10 |
| `examples/camera_pick_place` | Panda cameras | `transfer-blocks` | 10/10 | 10/10 |
| `examples/tracker_pick_place` | Panda bench | `transfer-blocks` | 10/10 | 10/10 |
| `examples/tracker_pick_place` | Panda bench | `stack-blocks` | 10/10 | 10/10 |

### The older app format

`examples/pick_place` (an app defining `run(rig)`) was written through the same loop. On ARMATURE,
ten held-out seeds each:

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

- **Realistic sensing.** `armature-panda-cameras-noisy` degrades depth and segments, but every
  camera rig still hands the policy per-object segment masks. Real detectors and segmenters, and a
  collision-aware planner, are not included.
- **Robustness sweeps as a gate.** Tasks can vary friction and mass per seed (`vary`), but there is
  no separate sweep that a policy must pass.
- **MuJoCo coverage.** MuJoCo supports block tasks, live state viewing and static exports. Interactive action replay remains ARMATURE-only.
- **More goal relations and tasks.** Insertion, sorting, containment.
- **Parallel agents.** One simulator process per worktree, results merged through git.
- **Hardware backends.** A real rig additionally needs automatic reset and learned or
  scripted verification, which the simulator gives away for free.
