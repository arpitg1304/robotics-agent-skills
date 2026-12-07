---
tags: [code-as-policy, policy-motion]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

In my robot program I grasp with `gripper.close()` which drives the position-controlled jaw to its fully closed value, then I lift right away at full speed. Sometimes the block squirts out sideways, sometimes it slowly slides down in the fingers during the carry. What should the grasp look like?
