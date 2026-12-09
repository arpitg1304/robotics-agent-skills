# Trying the harness by hand

A walk through the main features with the expected result of each step. Commands run from a
scratch folder, so the repository stays clean. The automated tests are in `tests/` (step 1).

## 0. Setup

```bash
cd /path/to/robotics-agent-skills          # your clone
export REPO="$(pwd)"
export EX="$REPO/harness/examples"
rah() { python3 "$REPO/harness/bin/rah" "$@"; }   # or use `rah` itself if you pip-installed the harness

rah setup armature                          # once: the ARMATURE simulator
rah setup mujoco                            # once: MuJoCo and the robot models (optional backend)

mkdir -p /tmp/rah-try && cd /tmp/rah-try
rah doctor
```

**Expect:** an `armature: …` line and a `mujoco: <version>, menagerie …, robots: panda` line.

## 1. Automated tests (about 45 s)

```bash
(cd "$REPO/harness" && python3 -m unittest discover -s tests)
(cd "$REPO/robot-env-protocol" && python3 -m unittest discover -s tests)
```

**Expect:** `OK` for both. The ARMATURE and MuJoCo tests are skipped, not failed, if that backend is not
installed.

## 2. Protocol conformance (about 2 s per rig)

```bash
rah conformance --rig mujoco-panda-cameras
rah conformance --rig armature-panda-bench
```

**Expect:** `13 passed, 0 failed, 0 skipped` for the MuJoCo camera rig. ARMATURE gives `12 passed`
and skips `capture`, because it renders cameras in a browser studio instead.

## 3. MuJoCo backend with an object tracker (about 5 s)

```bash
rah list                                    # includes mujoco-panda-bench and mujoco-panda-cameras
rah probe --rig mujoco-panda-bench          # the same device format as the ARMATURE rigs
rah run "$EX/tracker_pick_place/policy.py" --rig mujoco-panda-bench --task stack-blocks \
    --seeds 1 2 3 4 5 6 7 8 9 10
```

**Expect:** `10/10 episodes succeeded`.

## 4. MuJoCo cameras, and seeing what the camera sees (about 6 s)

```bash
rah run "$EX/camera_stack/policy.py" --rig mujoco-panda-cameras --task stack-blocks \
    --seeds 1 2 3 4 5 6 7 8 9 10
```

**Expect:** 10/10, with the worst goal error under about 5 mm.

To look at the images, run one episode with keyframes:

```bash
rah run "$EX/camera_stack/policy.py" --rig mujoco-panda-cameras --task stack-blocks \
    --seeds 1 --keyframes --out runs/kf
open runs/kf/episode-1/keyframes/           # macOS; xdg-open on Linux
```

**Expect:** about 40 overhead PNGs, one before and one after each step. The tower builds up
across them.

### The SO-101

```bash
rah probe --rig mujoco-so101-bench          # 5 joints and a revolute jaw in radians
rah run "$EX/camera_pick_place/policy.py" --rig mujoco-so101-cameras --task transfer-blocks --seeds 1
```

**Expect:** the probe lists five joints and a `revolute_jaw`. The camera policy, tuned for the
Panda, runs but is not expected to succeed on the SO-101's small blocks and rotating jaw.

## 5. One program, two simulators

```bash
rah run "$EX/camera_pick_place/policy.py" --rig armature-panda-cameras --task transfer-blocks
rah run "$EX/camera_pick_place/policy.py" --rig mujoco-panda-cameras   --task transfer-blocks
```

**Expect:** 5/5 on both, from the same unchanged file. ARMATURE renders its cameras in a
browser studio and is slower; MuJoCo renders them itself through the protocol's `capture`.

## 6. Blind runs

```bash
rah run "$EX/tracker_pick_place/policy.py" --rig mujoco-panda-bench --task transfer-blocks \
    --seeds 1 2 3 --blind --out runs/blind
head -30 runs/blind/report.json             # success, outcome, steps and last step only
head -c 300 runs/blind/episode-1/trace.jsonl   # no "objects" field
ls runs/.sealed/blind/                      # the evaluator's full data, sealed
```

**Expect:** the console reports `blind`. The run directory has no goal errors, progress, event
timeline or object positions; `runs/.sealed/blind/` has them.

## 7. Harder tasks (ARMATURE)

```bash
rah show task transfer-cluster              # shows its spawn and vary settings
rah run "$EX/camera_pick_place/policy.py" --rig armature-panda-cameras --task transfer-cluster \
    --seeds 1 2 3 4 5 6 7 8 9 10
```

**Expect:** some failures (about 5/10). This untuned policy opens the jaw fully and knocks the
neighbouring blocks, which is what the task tests.

```bash
rah run "$EX/camera_stack/policy.py" --rig armature-panda-cameras-noisy --task stack-blocks \
    --seeds 1 2 3
```

**Expect:** failures at `survey blocks`. Its perception assumes a clean depth image.

### The same scene on both simulators

`rah` generates scattered and clustered layouts from the seed itself, so both backends start an
episode identically:

```bash
rah run "$EX/camera_stack/policy.py" --rig armature-panda-cameras --task stack-scattered --seeds 1 --out runs/arm
rah run "$EX/camera_stack/policy.py" --rig mujoco-panda-cameras   --task stack-scattered --seeds 1 --out runs/mj
head -c 400 runs/arm/episode-1/trace.jsonl; echo; head -c 400 runs/mj/episode-1/trace.jsonl
```

**Expect:** both succeed, and the `objects` in the first trace row are the same on both.

## 8. Clean refusals

```bash
rah live "$EX/camera_stack/policy.py" --rig mujoco-panda-cameras --task stack-blocks
```

**Expect:** an error saying the mujoco backend cannot be watched in the browser studio yet.

```bash
rah run "$EX/tracker_pick_place/policy.py" --rig mujoco-panda-bench --task transfer-mixed --seeds 1
```

**Expect:** an error saying the MuJoCo backend supports blocks, not `mixed` parts.

## 9. Clean up

```bash
rm -rf /tmp/rah-try
```
