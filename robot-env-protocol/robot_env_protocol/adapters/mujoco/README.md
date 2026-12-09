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
  - No `mirror` or `replay` yet.
- **Scene settings:** `spawnPositions`, `friction`, `padFriction`, `mass`, `randomize`,
  `objectCount`, `maxSteps`. Tasks `transfer` and `stack`, parts `blocks`.
- **Fidelity:** rigid-body dynamics with soft contacts. These contact settings were chosen by
  measurement, not identified against a real robot:
  - Panda-sized flat fingertip pads.
  - A 5 ms contact time constant on parts and pads. MuJoCo's default 20 ms let a held block
    creep a centimetre in a fast carry.
  - A Panda jaw that adds about 10 N of grip per millimetre past contact.
- **World frame:** MuJoCo is +Z up. The adapter converts to the protocol's +Y-up world at the
  boundary: (x, y, z) to (x, z, −y).
