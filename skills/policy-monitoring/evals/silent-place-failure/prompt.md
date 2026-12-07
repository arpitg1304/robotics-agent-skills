---
tags: [code-as-policy, policy-monitoring]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

My policy places three blocks and prints 'done' after each release. In 4 of 10 trials a block ends up off its target but the program carries on and the final report says the task failed, with no error anywhere in my logs. How should the program detect this itself, and what should it do when it happens?
