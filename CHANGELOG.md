# Changelog

Notable changes to the skills collection. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/) as it applies to skills:

- **Major**: a skill or plugin is removed or renamed, so existing installs break.
- **Minor**: a skill or plugin is added, or a skill gains substantial new guidance.
- **Patch**: corrections, clarifications and fixes to tooling.

The agent harness (`harness/`, the `robot-harness` package) is experimental and versioned on
its own; see `rah --version`.

To release, move the `Unreleased` entries under a new version heading, merge, then push a
tag such as `v1.1.0`. The release workflow publishes that section as the GitHub release.

## [Unreleased]

### Added

- The `isaac-sim` asset guide includes an STL scale check for a gripper adapter.
- The `armature-authoring` skill and `rah author` command let agents inspect, patch, preview and execute Studio projects against a built ARMATURE checkout.
- The harness can evaluate Python placement policies, inspect recorded trials and display native MuJoCo states in the Studio viewer. The protocol includes matched bench scenes and evaluator frame metadata.

- **Policies:** one program format for the harness. A policy is a Python program of named
  steps using `rah.policy`; the same file runs as a fast batch (`rah run`, `rah verify`, with
  episodes side by side) and watched step by step (`rah live`: status, inputs, results, checks,
  tool state and camera keyframes per step, with run, pause and single-step controls).
- Camera rigs give policies RGB-D images with anonymous segments instead of a tracker; on
  bench rigs policies read the tracker and need no browser. Reference policies for both are in
  `harness/examples/`. Batch runs take about 1 s an episode with a tracker and 5 s with
  cameras.
- `harness/examples/camera_stack/`: a policy a coding agent wrote for the Panda camera rig's
  `stack-blocks` task in three development runs (10/10 on held-out seeds, about 600 steps).
- `rah export`: write an episode of a live run as a static replay page. A GitHub Pages site in
  `docs/` hosts a landing page and two replays.
- `code-as-policy` plugin: ten skills for writing robot behaviour as an executable program of
  named steps, on any harness: `code-as-policy` (entry point), `policy-perception`,
  `policy-motion`, `policy-monitoring`, `step-structured-programs`, `failure-repair`,
  `trial-evaluation`, `task-contracts`, `physical-safety-protocol` and `rig-onboarding`. Each
  has `references/` loaded on demand and two eval cases in the `claude plugin eval` format;
  `trial-evaluation` ships a dependency-free statistics script.
- Harder tasks: `stack-scattered` and `transfer-scattered` (parts scattered across the bench,
  clear of the targets), `transfer-cluster` (parts packed a centimetre apart, so an open jaw
  hits neighbours) and `transfer-mixed` (a block, a peg and a bottle). The scattered and
  clustered tasks vary part mass and friction per seed. Task files can now set `spawn`
  (`scatter` or `cluster` layouts per robot), `vary` (friction and mass ranges) and
  `tolerance` (how close counts as placed, published in `layout.tolerance`; camera rigs refuse
  an `at` tolerance below ARMATURE's own 18 mm, at which the studio they mirror ends the
  episode). Layouts and physics are drawn per seed, so a seed always gives the same scene.
- `rah run --blind` and `rah verify --blind`: report only what a real cell would (success,
  steps, the last step, errors, safety stops, the program's own logs and the robot's own
  readings). Goal errors, progress, the relation timeline, belief scores, object positions and
  replays are sealed in `runs/.sealed/` for the evaluator.
- An experimental MuJoCo backend (`rah setup mujoco`, rig `mujoco-panda-bench`): the MuJoCo
  Menagerie Panda behind the same backend protocol, with rigid-body contact physics, velocity-
  limited joint servos and gravity compensation. It runs `transfer` and `stack` tasks with blocks
  on a tracker bench or with an overhead and a wrist RGB-D camera (`mujoco-panda-cameras`); the
  reference policies for both solve them 10/10 unmodified. The SO-101 (`mujoco-so101-bench`,
  `mujoco-so101-cameras`) runs on the same compact-bench layout as ARMATURE's, with its own wrist
  camera.
- `robot-env-protocol/`: the backend protocol as its own package with no dependencies, for
  connecting any simulator or robot to any harness. It contains:
  - the specification (`PROTOCOL.md`) and JSON Schemas for its messages;
  - the client, and the ARMATURE and MuJoCo adapters (moved from `harness/rah/backends/`);
  - scene expansion;
  - a conformance suite (`python -m robot_env_protocol.conformance --rig ...`, or `rah
    conformance --rig ...`), whose own tests show it catches broken adapters.

  `rah` now depends on it; `rah.backend` re-exports what it used to define.
- Backend protocol: `hello` reports `capabilities`, and a new `capture` op lets a backend render
  its own cameras (RGB, depth, segments, calibration). `rah` uses it when offered and falls back
  to the browser studio otherwise.
- Task-file `spawn` and `vary` are expanded by the harness (`robot_env_protocol/scenes.py`) instead
  of the ARMATURE bridge, so every backend gets plain settings and a seed gives the same scene on
  every backend. The layouts are identical to those the bridge generated.
- `armature-panda-cameras-noisy`: a camera rig whose depth and segments are degraded like a
  real sensor's (`peripherals.cameras.noise`: range-dependent depth noise, a per-capture
  offset, holes on edges, ragged segment boundaries, missed pixels).
- `evals/code-as-policy-stack-blocks`: an example run in which an agent using an early version
  of these skills and `rah` made a simulated Panda stack three blocks (9/10 held-out), with its
  contract, notes, program and reports.

### Changed

- The `robot-perception` code examples (calibration, streaming, RGB, depth, point clouds,
  fusion and tracking) moved word for word to load-on-demand `references/`. `SKILL.md` drops
  from 1,640 to about 320 lines, under the 1,000-line budget.
- README and landing page lead with what the project does and an agent's measured result, with a
  "Start here" table. "Try it" starts on MuJoCo: no Node.js or browser needed. The results table
  covers the policies on both simulators (held-out seeds), and the social preview shows a live run.
- After `rah run`, the summary suggests the next command: the first failed step's records, how to
  watch or see the failing seed, or `rah verify` once the dev seeds pass. The summary line says
  "@ program" instead of "@ app".
- The harness no longer describes itself as running on hardware, which is not built yet.

- `rah init` writes a policy (`policy.py`); `--app` writes the older `run(rig)` app, which
  `rah run --app` still runs.
- `rah`: an app that returns before its episode ends with every goal relation holding is now
  reported as `returned_early` instead of the evaluator's label (often `slipped` or
  `off_target`), which pointed at the wrong problem; the summary states the success rule. The
  `rah init` template and the `robot-app-harness` skill now explain how an episode ends and list
  the run-time layout keys.

### Fixed

- `close_until_contact` with a coarse increment (including the default) could return
  `contact_at: None` while the jaw was still closing on a part. It now waits for the jaw to
  touch something or stop before reporting that nothing was caught.
- The policy API reference states the `at` tolerance, that the home pose hides part of the
  bench from the overhead camera, and that the gripper's `closed` value is not a grasp
  setting or the jaw's limit (`close_until_contact` stops there unless given `limit`, so a
  part narrower than it is never gripped). The perception reference parks the arm and rejects parts that touch the
  robot in the image; the motion skill makes measuring the grip setting an explicit step.

## [1.0.0] - 2026-12-06

First tagged release: 17 skills, installable as six Claude Code plugins.

### Added

- Claude Code plugin marketplace (`.claude-plugin/marketplace.json`) with one plugin per
  skill group: `robotics-foundations`, `ros`, `robot-perception`, `robot-deployment`,
  `robot-learning` and `robot-simulation`. No skill is in two plugins.
- Install instructions for the `npx skills` CLI.
- This changelog and a release workflow that publishes it.
- The skill validator checks that every skill is in exactly one plugin.

### Changed

- README restructured: grouped skill tables labelled with their plugin, a harness
  infographic, and collapsible per-agent setup.
- The agent harness is a pip-installable package with `rah setup`, `list` and `show`
  ([#15](https://github.com/arpitg1304/robotics-agent-skills/pull/15)).

## Before 1.0.0

Untagged history, newest first.

- **2026-11-19**: Robot learning and simulation skills: `lerobot`, `imitation-learning`,
  `robot-reinforcement-learning`, `robot-data-quality`, `mujoco`, `isaac-sim`, each with
  load-on-demand `references/`
  ([#14](https://github.com/arpitg1304/robotics-agent-skills/pull/14)).
- **2026-11-18**: Experimental agent harness (`rah`) and the `robot-app-harness` skill
  ([#13](https://github.com/arpitg1304/robotics-agent-skills/pull/13)).
- **2026-08-11**: Installer portability on macOS (bash 3.2, BSD find) and protection against
  path traversal and an empty target; skill names match their directories; description
  length limits enforced by a validator in CI; eval report caveats
  ([#6](https://github.com/arpitg1304/robotics-agent-skills/pull/6),
  [#9](https://github.com/arpitg1304/robotics-agent-skills/pull/9),
  [#11](https://github.com/arpitg1304/robotics-agent-skills/pull/11)).
- **2026-07-21**: Autohand Code setup instructions
  ([#10](https://github.com/arpitg1304/robotics-agent-skills/pull/10)).
- **2026-05-25**: README improvements
  ([#4](https://github.com/arpitg1304/robotics-agent-skills/pull/4)).
- **2026-03-24**: ROS 2 C++ examples use lambdas instead of `std::bind`
  ([#1](https://github.com/arpitg1304/robotics-agent-skills/pull/1)).
- **2026-03-02**: `docker-ros2-development`, `ros2-web-integration`, `robot-bringup` and
  `robotics-security`; the with/without-skills eval.
- **2026-02-26**: Initial six skills: `ros1`, `ros2`, `robotics-software-principles`,
  `robotics-design-patterns`, `robot-perception`, `robotics-testing`.

[Unreleased]: https://github.com/arpitg1304/robotics-agent-skills/compare/v1.0.0...HEAD
[1.0.0]: https://github.com/arpitg1304/robotics-agent-skills/releases/tag/v1.0.0
