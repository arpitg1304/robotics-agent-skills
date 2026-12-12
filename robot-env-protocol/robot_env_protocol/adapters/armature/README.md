# ARMATURE adapter

`bridge.mjs` connects the [ARMATURE](https://github.com/arpitg1304/armature) simulator: a
browser-native robot simulator with velocity-limited kinematic servos and approximate
collision. The bridge loads the simulator from a local ARMATURE checkout at run time, bundling it
with ARMATURE's own esbuild; no ARMATURE source is copied here.

- **Run:** `node bridge.mjs <path-to-ARMATURE>`. A rig selects it with `"backend": {"type": "armature"}`.
  The checkout is found from the rig's `backend.home`, then `$ARMATURE_HOME`, then
  `~/.cache/robot-harness/armature` (`rah setup armature`), then a checkout next to this
  repository.
- **Robots:** `panda`, `so101` (and `ur5e`, `xarm6`, untested here).
- **Capabilities:**
  - `mirror` and `replay`. A browser studio re-simulates episodes from `mirror` plus the actions
    of `step`; that is how `rah` watches runs and renders cameras.
  - No `capture`: camera images come from the studio, not from this process.
- **Scene settings:** `spawnPositions`, `friction`, `padFriction`, `mass`, `randomize`,
  `objectCount`, `maxSteps`, and ARMATURE's own task kinds and part types.
- **Fidelity:** not a validated dynamics model. Success here is not evidence of sim-to-real
  transfer.
