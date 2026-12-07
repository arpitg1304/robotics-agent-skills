---
tags: [agentic-robotics, step-structured-programs]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

This robot script works on my bench but fails on my friend's arm. Clean it up so it's more robust:

```python
def run(rig):
    rig.write('gripper', position=0.08)
    rig.step(50)
    q = rig.call('arm', 'ik', position=[0.3, 0.05, 0.1])['position']
    rig.write('arm', position=q)
    rig.step(200)
    rig.write('gripper', position=0.0)
    rig.step(50)
    q = rig.call('arm', 'ik', position=[0.3, 0.2, 0.1])['position']
    rig.write('arm', position=q)
    rig.step(200)
```
