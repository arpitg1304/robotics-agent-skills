# Read-only discovery on common stacks

All of these only read. Moving anything is step 5 and needs a yes.

## Linux devices

```bash
ls -l /dev/serial/by-id/           # USB serial adapters, by stable id
ls -l /dev/v4l/by-id/              # cameras, by stable id
v4l2-ctl --list-devices            # camera names and their /dev/video nodes (v4l-utils)
v4l2-ctl -d /dev/video0 --list-formats-ext   # resolutions and frame rates
lsusb                              # everything on USB, with vendor ids
```

A camera often exposes two `/dev/video*` nodes (one for metadata); use the one that lists
formats. Permissions: the user usually needs to be in the `dialout` (serial) and `video` groups.

## LeRobot

- `lerobot-find-cameras`: lists cameras and can save a test frame from each, useful for step 4.
- `lerobot-find-port`: identifies an arm's port by asking the person to unplug its cable. Ask
  before running it, since it needs their hands.
- Calibration files live in LeRobot's calibration directory, named by the robot id used when
  calibrating. Matching the right file to the right arm matters; if unsure, ask the operator,
  and never run `lerobot-calibrate` yourself (see `physical-safety-protocol`).
- See the `lerobot` skill for the SO-101 specifics.

## ROS 2

```bash
ros2 node list
ros2 topic list -t                         # topics with their types
ros2 topic hz /joint_states                # measured rate
ros2 topic echo --once /joint_states       # one sample
ros2 control list_controllers              # if ros2_control is used
ros2 run tf2_tools view_frames             # the TF tree, as a PDF
```

Check that `/joint_states` names match the URDF, that the TF tree is connected, and that camera
`frame_id`s exist in it.

## rah (this repository's harness, simulation)

```bash
rah list
rah probe --rig armature-panda-bench       # device descriptors: units, frames, rates, limits
rah show rig armature-panda-bench          # the rig manifest
```

The descriptors play the role of discovery and measurement. The sensor details matter: rah's
tracker reports in its own mounted frame, below the control rate, with noise.

## MCP servers

List the tools and read their schemas before calling any of them. Note which tools only read
(state, camera frames) and which move things; the moving ones follow
`physical-safety-protocol`.
