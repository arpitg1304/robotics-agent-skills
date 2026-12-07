---
tags: [code-as-policy, policy-perception]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

My pick-and-place policy finds blocks from an overhead RGB-D camera. The camera gives me unlabelled segments; I match each block to the segment whose mean RGB is closest to the block's reference colour. On some runs two different blocks get matched to the same segment and the arm goes to the wrong place. The reference colours are #db7757, #76b7e6 and #b5d47a but the rendered blocks look much paler. How should I fix the matching?
