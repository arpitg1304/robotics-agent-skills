---
tags: [code-as-policy, policy-motion]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

My stacking policy picks block B and moves it in a straight line at a fixed height of 6 cm to the stack, and it keeps knocking over block A, which is already placed and is 4 cm tall. B is also 4 cm tall and I grasp it near its top. I was going to raise the height constant to 8 cm. Is that the right fix?
