---
tags: [code-as-policy, policy-monitoring]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

To check whether each step of my manipulation policy succeeded I plan to send a camera frame to a vision-language model after every step and ask 'did the step succeed?', and just continue if it says yes. Good plan?
