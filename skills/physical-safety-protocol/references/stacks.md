# The protocol on common stacks

Find the stack's equivalents of four things before the first motion: **stop**, **preview**,
**limits** and **record**. Where one is missing, tell the operator.

## rah (this repository's harness)

Simulation only: nothing physical moves, so approval is not needed for `rah run` and
`rah verify`. The safety envelope still matters: leaving the workspace ends the episode, and a
`safety_violation` is a bug to understand, not noise to retry past (see `robot-app-harness`).
When code developed in rah is later run on hardware, the full protocol applies from the first
motion, with the simulator's fidelity limits stated.

## LeRobot

- **Hands-on tools for the operator:** `lerobot-calibrate`, `lerobot-setup-motors` and
  `lerobot-teleoperate` need a person at the robot. Ask them to run these.
- **Read-only discovery** is fine to run: `lerobot-find-port` (it asks the person to unplug a
  cable, so ask first), `lerobot-find-cameras`.
- **Recording and rollouts move the robot** (`lerobot-record` with a policy, `lerobot-rollout`,
  `lerobot-replay`): each needs a yes, and the first run of a new policy should be short and
  supervised.
- **Stop:** the documented way to end a session, plus torque off or power off for the bus. Know
  which one the operator should use before starting.
- **Limits:** feetech-based arms (SO-100/SO-101) clamp to calibrated ranges, but speed and
  workspace limits are mostly up to the calling code. Add your own: a maximum joint step per
  command, a maximum speed, and a floor height computed from forward kinematics.

## ROS 2

- **Preview:** MoveIt planning without execution, or a simulated `ros2_control` setup with mock
  hardware running the same controllers.
- **Stop:** the robot's e-stop input, or deactivating the active controllers with
  `ros2 control switch_controllers` (check the exact interface for the distro). Know which is
  wired to what; a software stop is not a hardware e-stop.
- **Limits:** joint limits in the URDF and controller configs, speed scaling, safety-rated
  limits on industrial arms. Do not edit any of them without asking.
- **Record:** `ros2 bag record` of commands and joint states for every hardware run.

## MCP servers and tool-calling robots

When the robot is exposed as tools (move_to, set_joint, gripper):

- Each tool call that moves hardware is a motion and needs a yes, unless the operator granted a
  level in writing for that session (see the autonomy table in SKILL.md).
- Check whether the server enforces limits itself, or trusts the caller. If it trusts the
  caller, say so, keep commands small, and prefer a server or harness that enforces limits.
- Prefer writing a program that the harness runs and records, over long chains of direct calls:
  it can be previewed, reviewed and replayed.

## Custom scripts

If the only interface is your own Python against a driver, build the four things first: a stop
that works from another terminal, a dry-run mode that prints the planned joint targets, limits
checked before every write, and a log of every command with a timestamp.
