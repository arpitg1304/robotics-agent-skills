---
name: rig-onboarding
description: >
  How a coding agent gets to know a robot setup (a rig: robot plus cameras and other devices)
  before writing programs for it: take the operator's description, compare it with what is
  actually connected, look through each camera and say what it sees, make one small approved
  motion and measure the result, then write a rig record that later work cites. Use this skill
  whenever a robot, arm, camera setup or rig is new to the session or has changed: "this is my
  SO-101", "get to know my robot", "set up my arm and cameras", "I moved the camera", "which port
  is the follower", "check the robot works", or before the first task on unfamiliar hardware.
  Also use it when a program fails on a rig nobody has checked recently. Pair it with
  physical-safety-protocol for the motion step.
---

# Rig Onboarding

Most failures on a new robot are not program bugs. They are wrong assumptions about the
setup: the wrong serial port, a camera that is the wrist camera when the code thinks it is the
overhead one, a joint that was never calibrated, a frame that is rotated. Onboarding replaces
assumptions with observations, once, and writes them down so every later session starts from
facts.

Onboarding moves the robot at most once, in one small approved motion. Everything else is
reading.

## The steps

### 1. Get a brief

Ask the operator for a sentence or two: which robot, whether anything else is attached (a
leader arm, a second robot), each camera and where it is mounted, and anything unusual
("the base is clamped near the edge of the table"). Their words are a hypothesis to check, and
they go into the record.

### 2. Compare the brief with what is connected

Run the stack's read-only discovery (serial ports, USB cameras, network devices, ROS topics;
see `references/stacks.md`). Ask about every mismatch rather than resolving it yourself:

- "You mentioned three cameras; I see two video devices. Is one unplugged?"
- "There are two serial adapters. Which one is the robot you want me to drive?"
- "I see a calibration file for an arm called `follower_a`, but the brief says `left`. Same arm?"

Prefer stable device paths (such as `/dev/serial/by-id/...`) over ones that change on reboot.

### 3. Connect and measure without moving

Open the devices and read for a few seconds: joint positions, update rates, camera frame
rates and frame age. Check that readings are sane (positions inside the calibrated range,
rates near nominal, no frozen values). Check camera images for being too dark, washed out or
out of focus, and say how to fix it.

### 4. Look through each camera

Take one frame from each camera and describe what you actually see: "this one looks down at a
dark mat with the arm's base at the bottom edge; this one is on the gripper, looking past the
jaws." Assign roles from what you see, never from device order or names. If a role contradicts
the brief, say so and ask.

### 5. One small motion, with a yes

Following `physical-safety-protocol`: propose the smallest motion that tests the chain from
command to joint, typically one distal joint a few degrees and back, and a small gripper
open/close. After the yes, run it and measure:

- **Did the commanded joint move by the commanded amount?** A small steady shortfall under
  gravity is common on hobby servos.
- **Did it come back?** Note the residual.
- **Did anything else move?** Other joints moving by more than about a degree, or any
  unexpected motion, means stop and tell the operator: wrong joint mapping, a loose part or a
  calibration problem.
- **Did the cameras see it?** The wrist camera's view should shift; the overhead camera should
  show the motion. This confirms the camera roles.

### 6. Write the rig record

Write what was observed to a file next to the work (for example `rig/record.md` plus a
machine-readable `rig/rig.json`). Template and fields: `references/rig-record.md`. Give it a
version or content hash, and cite that in every later run, so a result can always be traced to
the setup it was measured on.

### 7. Say what is ready, and what is not

Report the measured numbers and be explicit about what the setup supports now. "The arm and
both cameras work and the motion check passed. To pick objects from the table I still need the
camera calibrated to the table; that is not set up yet." Do not let the operator assume more
than was checked.

## When to onboard again

Re-run the relevant steps, and bump the record's version, when hardware is re-plugged or
moved, a camera is bumped or remounted, calibration is redone, or a program fails in a way that
suggests the setup changed (a constant offset that wasn't there yesterday). Read the record
before starting work on a rig, and check one or two of its facts cheaply (ports, a camera
frame) before trusting it.

## No hardware yet

If the operator has no robot, onboard a simulated one the same way (discovery, cameras,
motion check, record) and say plainly that it is simulated: servos are ideal, images are
rendered. Still ask before the motion step, to practise the habit.

## Checklist

- [ ] Brief recorded in the operator's words
- [ ] Every mismatch between brief and discovery asked about and resolved
- [ ] Each camera's role assigned from its image
- [ ] One approved motion, measured: amount, return, crosstalk
- [ ] Rig record written, versioned, and reported with its numbers
- [ ] What is not yet supported stated plainly
