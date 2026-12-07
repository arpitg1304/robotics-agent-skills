---
tags: [code-as-policy, policy-perception]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

I back-project all the pixels of a block's mask from an angled depth camera into the world and use their centroid as the grasp point. The gripper keeps arriving about 1 cm off toward the camera side and a bit too high. The calibration is fine: a known target projects to the right pixel. What's wrong and what should I use instead?
