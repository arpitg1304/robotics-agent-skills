# robot-env-protocol, version 1

How a simulator (or a real robot) connects to a harness. A backend that implements this protocol
runs every rig, task, program, evaluator and report of a harness built on it (such as `rah` in
this repository) without changes. Two backends implement it today: ARMATURE
(`robot_env_protocol/adapters/armature/bridge.mjs`, JavaScript) and MuJoCo
(`robot_env_protocol/adapters/mujoco/bridge.py`, Python).

The design has one idea that most simulator interfaces lack: **two channels**.

- **The device channel** is what a program may use: device descriptors, the task layout,
  sensor readings, actuator commands, services such as IK, and time. A real robot can offer
  exactly this, so a program written against it carries over to hardware.
- **The evaluator channel** is ground truth: whether the goal holds, how far each part is from
  its target, when each relation became true or false, and how right the program's beliefs
  were. It goes to whoever judges the run, never to the program. Blind development and honest
  held-out scores rest on keeping the two apart.

## Transport

A backend is a process. It reads one JSON object per line on stdin and writes one JSON object
per line on stdout, one response per request, in order. Logs and warnings go to stderr, never
stdout. The harness starts one backend process per session and talks to it from one thread.

Request: `{"op": "<name>", ...fields}`.
Response: `{"ok": true, "result": {...}}` or `{"ok": false, "error": "<message>"}`.

An error answers that request only: the backend stays usable, and the harness reports the
message. Error messages are read by people and by coding agents, so say what was wrong and what
would be accepted (`"arm position must be 5 finite numbers."`).

A rig selects a backend with `"backend": {"type": ...}`: `armature`, `mujoco`, or
`{"type": "command", "argv": [...]}` for any executable that speaks this protocol.

## Lifecycle

```text
hello → configure → ( reset → { read | write | call | step | mark | claim | capture }* → finish )*
```

`configure` loads a rig and may be called again to switch rigs. Each episode starts with `reset`
and ends with `finish`. The harness may also send a `reset` only to learn a layout (see `spawn`
below) and follow it with another `reset`; a backend must allow that.

## World conventions

- **World frame:** right-handed, metres, **+Y up**, the bench top at y = 0. Backends whose
  simulator uses another convention convert at the protocol boundary (MuJoCo is +Z up; its
  bridge maps (x, y, z) to (x, z, −y)).
- **Angles:** radians. Quaternions are `[x, y, z, w]`.
- **Time:** simulated time advances only on `step`, in control ticks of `1 / control_hz`
  seconds. A slow program does not skew timing. `stamp` is simulated seconds.
- **Determinism:** the same rig, scene, seed and sequence of requests give the same responses,
  bit for bit. Replays, reproducible failures and fair comparisons depend on it.

## Operations

| `op` | Fields | Result |
| --- | --- | --- |
| `hello` | | `protocol` (1), `backend`, `version`, `robots`, `control_hz`, `fidelity`, `capabilities` |
| `configure` | `rig` (the rig manifest) | `devices` (descriptors), `safety` |
| `reset` | `scene`, `goal`, `tolerance`, `seed` | `seed`, `control_hz`, `step_budget`, `layout` |
| `read` | `device` | the device's latest sample, with `stamp` |
| `write` | `device`, `command` | `{}`; the target holds until replaced |
| `call` | `device`, `method`, `params` | the service's result |
| `step` | `n` (default 1), `actions` (optional) | `step`, `stamp`, `done`; with `actions`, the targets applied on each tick |
| `mark` | `label` | `{}`; names the phase in the trace and the events |
| `claim` | `kind`, fields | `{}`; scored in the report, nothing returned |
| `capture` | `camera` | one camera image (capability `capture`) |
| `mirror` | | the exact simulator configuration (capability `mirror`) |
| `finish` | | `report`, `trace`, `replay` (or `null`) |

After the episode ends (`done`), `step` and `write` are errors until the next `reset`.

### `hello` and capabilities

`fidelity` is one honest sentence about what the simulation is and is not, shown to users.
`capabilities` says what the backend offers beyond the core:

| Key | Meaning |
| --- | --- |
| `capture` | The backend renders its own cameras through `capture` |
| `mirror` | A browser studio can re-simulate the backend's episodes from `mirror` plus the actions of `step`, which the harness uses to watch runs and, without `capture`, to render cameras |
| `replay` | `finish` returns a `replay` that `rah replay` and `rah export` can show |
| `scene` | The scene settings the backend accepts (below) |
| `tasks`, `objects` | The task kinds and part types `reset` accepts |

A backend that omits `capabilities` is treated as `{"mirror": true}`. The harness refuses an
operation a backend cannot support before the episode starts, not partway through it.

### `configure`: devices

The rig manifest names a robot, its peripherals (a tracker, cameras with optional noise) and a
safety envelope. The backend answers with a **descriptor** per device: enough for a program to
use the device without knowing the backend.

```jsonc
"arm": {
  "kind": "actuator", "type": "serial_arm", "model": "...", "interface": "joint_position",
  "control_hz": 30,
  "joints": [{"name": "...", "unit": "rad", "lower": -2.9, "upper": 2.9}, ...],
  "frames": {"world": "...", "base": {"parent": "world", "xyz": [x, y, z]}, "tcp": "..."},
  "read": {...}, "write": {...},          // what read returns and write accepts, in words
  "services": {"ik": {...}, "fk": {...}}  // parameters, returns, notes
},
"gripper": {
  "kind": "actuator", "type": "parallel_jaw" | "revolute_jaw", "interface": "position",
  "unit": "m" | "rad", "lower": ..., "upper": ..., "open": ..., "closed": ..., "speed": ...
},
"tracker": {                              // only on rigs with one
  "kind": "sensor", "type": "object_tracker", "rate_hz": 15, "noise_m": 0.001, "frame": "tracker",
  "mount": {"parent": "world", "xyz": [...], "rpy": [...], "convention": "world_T_tracker; rpy applied Z-Y-X"}
}
```

- `lower` and `upper` are hard limits. `open` and `closed` are nominal positions, not limits
  and not grasp settings.
- A mount's `rpy` is applied Z-Y-X: the rotation is Rz(yaw) · Ry(pitch) · Rx(roll), as in
  `rah.policy.mount_to_world`.
- Cameras are described by the harness from the rig manifest, not by the backend.

### Device reads, writes and services

| Device | `read` returns | `write` accepts |
| --- | --- | --- |
| `arm` | `position` (rad per joint), `velocity`, `tcp` ([x, y, z] in the world) | `position`: absolute joint targets; the servo is velocity limited |
| `gripper` | `position` (opening in the descriptor's unit), `object_detected` (both jaws touch the same part) | `position`: absolute opening target |
| `tracker` | `stamp`, `frame`, `objects`: `[{id, class, position, orientation}]` in the tracker's frame | |

A slow sensor returns its last sample until the next one is due; programs compare `stamp`.

Arm services through `call`:

- `ik {position, seed?}` → `{position: joints, residual: metres}`. Reaches `position` with the
  tool pointing straight down, starting from `seed` (default: the current joints). It always
  returns its best answer; a large `residual` means the point is out of reach.
- `fk {position: joints}` → `{tcp}`.

### `reset`: scene, goal, tolerance, layout

`scene` holds plain settings:

| Setting | Meaning |
| --- | --- |
| `task` | `transfer` (each part to its own target) or `stack` (one tower), plus backend-specific kinds |
| `object`, `objectCount` | Part type and number |
| `randomize` | The backend's own small jitter of start positions and part masses |
| `maxSteps` | Step budget |
| `spawnPositions` | Start positions per part, `[x, y, z]`; the backend sets the height so the part rests on the bench |
| `friction`, `padFriction`, `mass` | Surface friction, fingertip friction, part mass (kg) |

Task files may also use `spawn` (scattered or clustered layouts) and `vary` (physics ranges).
**The harness expands these into the plain settings above before calling the backend**
(`robot_env_protocol/scenes.py`, which any harness can use), so every backend produces the same
scene for the same seed. A backend that
receives `spawn` or `vary` should refuse it.

`goal` is a list of relations: `{"rel": "at", "a": "object_<i>", "b": "target_<j>"}` (the
part's centre within `tolerance.at_m` of the target, in 3D) or `{"rel": "on", "a":
"object_<i>", "b": "object_<j>"}` (resting on another part: centres one half-height plus one
half-height apart within `on_vertical_m`, and within `on_lateral_m` horizontally). Without a
`goal`, each part `object_i` must be `at` `target_i`. `tolerance` defaults to 18 mm for `at`,
and for `on` to 8 mm vertically and half the lower part's grip width laterally.

The result's `layout` is the public description of the job, what a cell drawing would show:

```jsonc
"layout": {
  "frame": "world",
  "goal": [{"rel": "at", "a": "object_0", "b": "target_0"}, ...],
  "targets": [{"name": "target_0", "position": [x, y, z], "note": "object centre when placed"}, ...],
  "parts": [{"name": "object_0", "tracker_id": 0, "class": "blocks", "height_m": 0.04, "grip_width_m": 0.04}, ...],
  "home_tcp": [x, y, z],
  "clearance_height_m": 0.27,
  "tolerance": {"at_m": 0.018, "on_vertical_m": 0.008, "on_lateral_m": null, "note": "..."}
}
```

The layout never contains where the parts actually are: programs find that out with their
sensors.

### `capture`: cameras

For backends with the `capture` capability. The rig manifest lists the cameras
(`peripherals.cameras.names`, `width`, `height`).

```jsonc
{
  "camera": "overhead", "width": 640, "height": 480, "step": 120, "stamp": 4.0,
  "K": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
  "world_from_optical": [[...4], [...4], [...4], [0, 0, 0, 1]],
  "rgb_png": "<base64 PNG, 8-bit RGB>",
  "depth": "<base64 float32, row-major: metres along the optical axis, NaN where nothing was hit>",
  "segments": "<base64 uint32, row-major: 0 background, 1 robot, 2 scenery, 10 + i part i>",
  "object_ids": [10, 11, 12]
}
```

- **Optical frame:** +x right, +y down, +z forward. Pixel (u, v) has its centre at
  (u + 0.5, v + 0.5), so a world point projects to u = fx·x/z + cx − 0.5.
- **Segment IDs** from the backend are *not* anonymous. The harness shuffles part IDs per
  episode and applies any configured camera noise before a program sees the view, so programs
  must identify parts by appearance, as they would with a real segmenter.

Backends without `capture` (ARMATURE) are rendered by a browser studio that re-simulates the
episode from `mirror`; the harness strips the studio's labels and poses the same way.

### `claim`: beliefs

A program may state what it believes, to be scored against ground truth in the report.
`{"kind": "object_position", "id": <part index>, "position": [x, y, z]}` or `{"kind":
"holding", "id": <part index or null>}`. The response is empty whether the claim is right or
wrong: it is the evaluator channel, not a sensor.

### `finish`: report, trace, replay

```jsonc
"report": {
  "success": false, "outcome": "slipped", "progress": 0.78,
  "steps": 1800, "sim_seconds": 60.0, "step_budget": 1800, "out_of_budget": true,
  "goal": [{"relation": "at(object_2,target_2)", "holds": false, "error_m": 0.21}, ...],
  "goal_error_m": [0.003, 0.002, 0.21],
  "milestones": [{"object": "object_0", "grasped": true, "lifted": true, "placed": true}, ...],
  "safety_violation": null, "disturbed": null, "limit_clamps": 0, "last_mark": "carry object_2",
  "beliefs": {"checked": 9, "wrong": 0, "max_position_error_m": 0.0009, "worst": [...]},
  "events": [{"step": 734, "mark": "lift object_2", "relation": "held(object_2)", "holds": false, "gripper_open": false}, ...]
}
```

- **Success:** every goal relation holds, the gripper is open, and every part moves slower than
  0.035 m/s, for 15 consecutive ticks. The episode ends the moment that is true, on the step
  budget, or when the tool leaves the rig's `safety.workspace` box.
- **`outcome`**, when not `success`, is the first that applies:
  1. `safety_violation`;
  2. `fell` (a part below the bench);
  3. `never_grasped`;
  4. `slipped` (a part left the closed jaw in mid-air);
  5. `not_released`;
  6. `disturbed` (a placed part was moved while not held);
  7. `off_target`.

  The harness adds `app_error` and `returned_early`.
- **`progress`:** stage credit, the fraction of grasped, lifted and placed stages reached.
- **`events`:** the relation timeline, each change with the step and the program's current mark.

`trace` is a list of rows every few ticks: `{step, mark, q, tcp, objects, grasped}`, where
`objects` are true part positions. `replay` is backend-specific (`null` if the backend has no
`replay` capability).

## What a harness does on top (`rah`, for example)

These are not the backend's job, so every backend gets them:

- **Scene expansion:** `spawn` and `vary`, from the seed.
- **Camera privacy and noise:** part IDs shuffled per episode; depth noise, holes and ragged
  segments if the rig asks for them.
- **Blind runs:** `rah run --blind` reports to the developer only what a real cell could tell.
  That is success, an operator-visible outcome (`success`, `failed`, `app_error`,
  `safety_violation`, `out_of_budget`, `returned_early`), steps, the last mark, and the
  program's own logs. The trace keeps robot columns only, and everything else is sealed in
  `runs/.sealed/`.
- **Programs:** the `rah.policy` runtime turns primitives (`move_to`, `close_until_contact`,
  `look`) into protocol requests, so programs never speak the protocol themselves.
- **Ledgers, reports, held-out discipline.**

## Writing a backend

1. Answer `hello` with your capabilities and an honest `fidelity` line.
2. Map your robot to the descriptors above: an arm with joint-position targets and `ik`/`fk`,
   and a gripper with an opening and a contact signal.
3. Convert your simulator's frame to +Y up at the boundary.
4. Accept the plain scene settings you can honour, and refuse the rest with a clear message.
5. Keep ground truth out of every device reply, except sensors that model one (a tracker reads
   ground truth plus its configured noise, like a motion-capture system).
6. Be deterministic per seed.
7. Implement `capture` if you can render. Otherwise programs on your camera rigs need `mirror`
   and a studio.
8. Run the conformance suite against a rig that uses your backend:
   `python -m robot_env_protocol.conformance --rig my-rig.json`. It checks message shapes
   against `robot_env_protocol/schemas/`, frames, reads, time, IK and FK, control, determinism,
   refusals, channel separation, `spawnPositions` and camera calibration.

A real robot can implement the device channel the same way: descriptors, reads, writes, `ik`,
and time that advances by `step`. It has no ground truth to report, which is exactly what a
blind run already reports.
