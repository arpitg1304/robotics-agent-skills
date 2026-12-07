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

### Changed

- `rah`: an app that returns before its episode ends with every goal relation holding is now
  reported as `returned_early` instead of the evaluator's label (often `slipped` or
  `off_target`), which pointed at the wrong problem; the summary states the success rule. The
  `rah init` template and the `robot-app-harness` skill now explain how an episode ends and list
  the run-time layout keys.
- `failure-repair`, `task-contracts`, `step-structured-programs`, `trial-evaluation`: grip
  force as a measured setting, drift measured per unit that matters, a one-change run note,
  goal relations read from the run rather than guessed, and a check that development trials
  exercised every branch of the program. `agentic-robotics` loads skills by phase.

### Added

- `agentic-robotics` plugin: seven skills for a coding agent doing physical trial-and-error on
  any harness: `agentic-robotics` (entry point), `physical-safety-protocol`, `rig-onboarding`,
  `task-contracts`, `step-structured-programs`, `failure-repair` and `trial-evaluation`.
  Each has `references/` loaded on demand and two eval cases in the `claude plugin eval`
  format; `trial-evaluation` ships a dependency-free statistics script.
- `evals/agentic-robotics-stack-blocks`: a fresh agent using only these skills and `rah` made a
  simulated Panda stack three blocks: 9/10 held-out seeds, with the one failure diagnosed from
  its own step records before verification. Contract, notes, program, reports, and recordings
  of two held-out episodes in the README.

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
