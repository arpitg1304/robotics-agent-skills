# MuJoCo adapter

`bridge.py` runs [MuJoCo](https://mujoco.org) with robot models from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), loaded from a local
checkout at run time.

- **Run:** `<python-with-mujoco> bridge.py <path-to-mujoco_menagerie>`. A rig selects it with
  `"backend": {"type": "mujoco"}`. `rah setup mujoco` creates the Python environment (`mujoco`,
  `numpy`) and fetches only the Panda and SO-101 models (about 70 MB). `RAH_MUJOCO_PYTHON` and
  `MENAGERIE_HOME` override the locations.
- **Robots:**
  - `panda`: Franka Emika Panda. Gravity compensation; a parallel jaw in metres.
  - `so101`: the SO-101. Hobby-servo gains with no compensation; a revolute jaw in radians, and
    its own wrist camera. Its compact-bench layout matches ARMATURE's (26 mm blocks, 60 mm apart).
- **Capabilities:**
  - `capture`: RGB, depth and segments, rendered offscreen, about 25 ms per 640 × 480 view.
  - [`stateFrames`](../../../PROTOCOL.md#state-frames) v1 streams absolute native poses for display.
    Request `frame` at reset or reconnect and `step` with `frames: true` for each batch.
  - [`binaryModel`](../../../PROTOCOL.md#binary-models) v1 exports a compiled model and state for
    trusted local use via `model`. The model is serialized only on demand.
  - Action-based `mirror` and `finish` replay payloads remain unavailable.
- **Scene settings:** `spawnPositions`, `goalPositions`, `objectMasses`, `friction`, `padFriction`, `mass`, `randomize`,
  `objectCount`, `maxSteps`. Tasks `transfer` and `stack`, parts `blocks`.
- **Matched scenes:** pass a [resolved v1 scene](../../../PROTOCOL.md#reset-scene-goal-tolerance-layout) for Panda or SO-101 block transfer or stacking.
- **Fidelity:** rigid-body dynamics with soft contacts. These contact settings were chosen by
  measurement, not identified against a real robot:
  - Panda-sized flat fingertip pads.
  - A 5 ms contact time constant on parts and pads. MuJoCo's default 20 ms let a held block
    creep a centimetre in a fast carry.
  - A Panda jaw that adds about 10 N of grip per millimetre past contact.
- **World frame:** MuJoCo is +Z up. The adapter converts to the protocol's +Y-up world at the
  boundary: (x, y, z) to (x, z, −y).


The evaluator's `frame` computes transforms from integrated joint positions at the control tick.
The existing sensor path uses MuJoCo's cached derived transforms for camera images and the
arm's TCP reading. Those cached transforms can be one physics substep (1/480 s) earlier during
motion. Use each image's own `world_from_optical` for back-projection.
