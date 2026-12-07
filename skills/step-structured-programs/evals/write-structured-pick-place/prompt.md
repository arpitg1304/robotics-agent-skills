---
tags: [agentic-robotics, step-structured-programs]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

Write app.py for a pick-and-place on a rig with three devices: arm (joint positions, with an 'ik' service via rig.call), gripper (open/closed, reports object_detected) and tracker (object positions in its own mounted frame; the mount transform is in rig.devices['tracker']['mount']). Move object_0 onto target_0. The API is rig.read(device), rig.write(device, **command), rig.call(device, method, **params), rig.step(n), rig.mark(label), rig.claim(kind, **fields), and rig.task['layout'] has the target positions.
