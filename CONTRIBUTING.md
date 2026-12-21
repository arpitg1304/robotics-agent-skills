# Contributing

Thanks for helping make AI agents better robotics engineers.

This repo is most useful when each skill is practical, opinionated, and grounded in
real failure modes from robot software.

## Good First Contributions

- Add a missing anti-pattern to an existing skill.
- Add a production checklist to a skill.
- Add a small, realistic code example.
- Improve the eval prompts or add another before/after eval.
- Make an eval build-verified: get a generated package to `colcon build` and record how.
- Start one of the [proposed skills](#proposed-skills).

## Skill Structure

Each skill lives in `skills/<skill-name>/SKILL.md` and starts with YAML frontmatter:

```yaml
---
name: robot-navigation
description: >
  Nav2, SLAM, localization, costmaps, planners, behavior trees, recovery behaviors,
  and ROS2 navigation deployment. Use this skill when the user mentions Nav2,
  AMCL, map_server, costmap tuning, BT Navigator, planner plugins, controller
  plugins, recoveries, localization, or mobile robot navigation.
---
```

Then include:

- When to use the skill.
- Core patterns.
- Working code or configuration examples.
- Common pitfalls and anti-patterns.
- Testing and debugging notes.
- Production checklist.

The `name` **must** match the skill's directory name exactly, and `description` must stay
under 1024 characters — agents will not load a skill that violates either constraint.

A new skill also has to be listed in exactly one plugin in
[`.claude-plugin/marketplace.json`](.claude-plugin/marketplace.json), which is how Claude Code
users install it. Add `"./skills/<skill-name>"` to the `skills` array of the plugin whose
group it belongs to, and add a link to it in the matching README section.

## Validating Your Change

```bash
python3 scripts/validate_skills.py   # frontmatter, name/directory match, README links, plugins
claude plugin validate .             # marketplace schema, if you have Claude Code installed
bash -n install.sh                   # installer syntax
```

Both run in CI on every pull request, along with an `install.sh` smoke test on Linux and
macOS. The validator needs no dependencies beyond Python 3.

It also warns when a `SKILL.md` exceeds 1,000 lines. That is a budget, not an error: past
that size a skill costs a lot of context every time it triggers, and the detail is better
placed in a `references/` file the agent loads only when it needs it.

## Harness Changes

`harness/` has its own tests. The backend tests need an
[ARMATURE](https://github.com/arpitg1304/armature) checkout with `npm ci` run and
`ARMATURE_HOME` pointing at it; without one they are skipped.

```bash
cd harness && python3 -m unittest discover -s tests
```

A new backend is any executable that speaks the protocol in
[harness/README.md](harness/README.md). The evaluator belongs in the backend: nothing an
application can read may carry ground truth.

## Review Checklist

Before opening a PR:

- `python3 scripts/validate_skills.py` passes.
- The skill has specific trigger language in `description`.
- Examples use realistic ROS names, QoS settings, parameters, and launch patterns.
- Advice distinguishes simulation, development, and production when it matters.
- Safety-critical behavior fails closed or degrades gracefully.
- Tests, diagnostics, and observability are covered where relevant.
- The README skill table or roadmap is updated if needed.
- The skill is in one plugin in `.claude-plugin/marketplace.json`.
- `CHANGELOG.md` has a line under `Unreleased`.

## Style

- Prefer concrete examples over generic advice.
- Mention the failure mode the pattern prevents.
- Keep code snippets small enough to copy, but complete enough to run.
- Avoid claiming universal best practices when ROS distribution, DDS vendor, hardware,
  or robot class changes the answer.

## Proposed skills

- `robot-navigation` — Nav2, SLAM, localization, costmaps, planners, recovery behaviors.
- `robot-manipulation` — MoveIt2, grasp planning, planning scenes, TF, pick-and-place.
- `ros2-control` — hardware interfaces, controllers, update loops, real-time pitfalls.
- `gazebo` — Gazebo with ROS 2, sim clock, resets, sensors.
- `robot-description` — URDF, Xacro, inertials, collision meshes, robot_state_publisher.
- `robot-debugging` — ros2 doctor, rqt, tracing, rosbag replay, diagnostics.
- `robot-learning-deployment` — on-robot inference, latency budgets, async execution, model serving.
- `multi-robot-systems` — namespaces, fleets, DDS partitions, task allocation.
