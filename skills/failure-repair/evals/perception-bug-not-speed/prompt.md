---
tags: [agentic-robotics, failure-repair]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

Placement keeps missing the target, always by roughly 4 cm toward the camera side, and sometimes the grasp misses entirely. Here's the summary from the last run:

seed 1 off_target  belief check: 0 wrong claims, max position error 41.2 mm - suspect sensor integration
seed 2 never_grasped belief check: max position error 39.8 mm
seed 3 off_target  belief check: max position error 42.0 mm

I think we should slow down the approach. Can you fix it?
