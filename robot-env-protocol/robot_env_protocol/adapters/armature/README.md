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
- **Scene settings:** `spawnPositions`, `goalPositions`, `objectMasses`, `friction`, `padFriction`, `mass`, `randomize`,
  `objectCount`, `maxSteps`, and ARMATURE's own task kinds and part types.
- **Matched scenes:** pass a [resolved v1 scene](../../../PROTOCOL.md#reset-scene-goal-tolerance-layout) for Panda or SO-101 block transfer or stacking.
- **Fidelity:** not a validated dynamics model. Success here is not evidence of sim-to-real
  transfer.

## Studio project authoring

Use the one-shot Python adapter for a trusted ARMATURE checkout built with `npm run build`.
This runs the same experiment module as the Studio authoring tools.

```python
from robot_env_protocol.adapters.armature.author import author

status, response = author({"op": "inspect"}, timeout=30)
if status == 0:
    project, revision = response["project"], response["revision"]
```

Pass `home` to choose a specific ARMATURE checkout. Each call sends one JSON object on
stdin to `dist/armature-experiment.mjs` and returns its exit status and response dictionary.
See [the harness guide](../../../../harness/README.md#author-a-studio-project) for operations,
request fields and status codes. A timeout raises `TimeoutError`. Missing installations and
unusable replies raise `BackendError`. Authoring and preflight run outside the robot device
channel. Keep their scene state, repair suggestions and scores with evaluator artifacts.
