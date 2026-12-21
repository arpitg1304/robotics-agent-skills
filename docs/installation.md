# Install the skills

[Browse skills](../README.md#robotics-knowledge-skills) · [Choose a bundle](#recommended-bundles) · [ROS 2 on AIPM](https://www.aipm-registry.com/skills/arpitg1304/ros2/1.0.0)

**Claude Code plugin.** Each group of skills is one plugin. Add the marketplace once,
then install the plugins you want.

```text
/plugin marketplace add arpitg1304/robotics-agent-skills
/plugin install ros@robotics-agent-skills
```

Alternatively, choose one of these commands in Claude Code 2.1.275+.

```text
/plugin install robotics-foundations --marketplace arpitg1304/robotics-agent-skills
/plugin install ros                  --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-perception     --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-deployment     --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-learning       --marketplace arpitg1304/robotics-agent-skills
/plugin install robot-simulation     --marketplace arpitg1304/robotics-agent-skills
/plugin install code-as-policy       --marketplace arpitg1304/robotics-agent-skills
```

**Any agent, with the [skills CLI](https://github.com/vercel-labs/skills).** It installs
into Claude Code, Cursor, Codex, Copilot and other agents:

```bash
npx skills add arpitg1304/robotics-agent-skills                                  # choose interactively
npx skills add arpitg1304/robotics-agent-skills --skill ros2 --skill robotics-testing
```

**From a clone**, with `install.sh`:

```bash
git clone https://github.com/arpitg1304/robotics-agent-skills.git
cd robotics-agent-skills
./install.sh --list                                            # every available skill
./install.sh --target ../my_robot/.claude/skills               # the ROS2 application bundle
./install.sh --target ../my_robot/.claude/skills --skills all  # everything
```

**Where each agent looks for skills:**

<details>
<summary><b>Claude Code</b></summary>

Install the plugins from this repository's marketplace (above), or copy
skills into your project's `.claude/skills/` directory. Claude Code discovers each
`SKILL.md` and triggers it from the YAML `description` field.

```bash
./install.sh --target /path/to/your/robot/.claude/skills --skills ros2 robotics-testing
```

</details>

<details>
<summary><b>Autohand Code</b></summary>

Project skills live under `<project>/.autohand/skills/`; user-level skills under
`~/.autohand/skills/`.

```bash
./install.sh --target /path/to/your/robot/.autohand/skills --skills ros2 robotics-testing
```

</details>

<details>
<summary><b>Claude Projects</b></summary>

Place the skill directories in your project's `/mnt/skills/user/` directory.

</details>

<details>
<summary><b>Cursor, Copilot-style agents and custom frameworks</b></summary>

Load the relevant `SKILL.md` as system-prompt context when a task matches it:

```python
from pathlib import Path

SKILLS = {
    "ros2": "skills/ros2/SKILL.md",
    "testing": "skills/robotics-testing/SKILL.md",
    "perception": "skills/robot-perception/SKILL.md",
    "bringup": "skills/robot-bringup/SKILL.md",
    "security": "skills/robotics-security/SKILL.md",
}

def load_skill(task_description: str) -> str:
    text = task_description.lower()
    for trigger, path in SKILLS.items():
        if trigger in text:
            return Path(path).read_text()
    return ""
```

</details>

## Recommended bundles

Skills that work well together for common projects. Pass them to `install.sh --skills` or
to `npx skills add ... --skill`.

| Building | Skills |
| --- | --- |
| ROS2 application *(installer default)* | `ros2` `robotics-software-principles` `robotics-testing` `robot-bringup` |
| Robot perception | `ros2` `robot-perception` `robotics-testing` `docker-ros2-development` |
| Production robot | `ros2` `robot-bringup` `robotics-security` `robotics-testing` |
| Web dashboard | `ros2` `ros2-web-integration` `robotics-security` `robot-bringup` |
| ROS1 maintenance | `ros1` `robotics-software-principles` `robotics-testing` |
| Robot learning on LeRobot hardware | `lerobot` `imitation-learning` `robot-data-quality` `robot-app-harness` |
| RL in simulation | `robot-reinforcement-learning` `mujoco` or `isaac-sim` `robotics-testing` |
| Writing robot behaviour as code | the `code-as-policy` plugin, plus `robot-app-harness` for the harness or `lerobot` for SO-101 hardware |
