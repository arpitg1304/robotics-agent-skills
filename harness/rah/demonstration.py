"""Compile replay-verified Panda transfers to the restricted Studio tracker dialect."""
import hashlib
import json
import sys
from pathlib import Path

from robot_env_protocol.client import BackendError


def register(commands):
    parser = commands.add_parser("derive", help="Replay a Pilot transfer or sort and generate a tracker policy.")
    parser.add_argument("report", type=Path, help="Pilot JSON exported by Armature, or - for stdin.")
    parser.add_argument("--out", type=Path, required=True, help="New directory for policy.py and skill.json, or - for JSON stdout.")
    parser.add_argument("--armature", help="Built Armature checkout (defaults to ARMATURE_HOME).")
    parser.set_defaults(handler=command)


def compile_policy(skill):
    """Use measured carry pace and first-lift order. Never copy demonstration coordinates."""
    from .studio_policy import parse

    if skill.get("format") != "armature-transfer-skill-v1":
        raise ValueError("Unsupported transfer skill.")
    order = skill.get("order")
    speed = skill.get("carryMmPerSecond")
    if order not in ([0], [0, 1], [1, 0]) or type(speed) is not int or speed <= 0:
        raise ValueError("Invalid transfer sequence or carry speed.")
    gap = skill.get("jawOffsetMm")
    if type(gap) is not int or not 1 <= gap <= 5:
        raise ValueError("Expected a stable Panda jaw offset of 1 to 5 mm.")
    sequence = "range(len(goals) - 1, -1, -1)" if order == [1, 0] else "range(len(goals))"
    carry = min(200, max(120, speed)) / 1000
    source = f'''from rah import policy as p

# Pilot transfer adapted to live tracker observations and public goal relations.
ctx = p.connect()
mount = ctx.devices["tracker"]["mount"]
opening = ctx.devices["gripper"]["open"]
# Flat mixed-width bench only. Avoid prolonged unsupported carries.
clearance = 0.12
goals = ctx.layout["goal"]

for index in {sequence}:
    goal = goals[index]
    part = ctx.part(goal["a"])
    tx, ty, tz = ctx.target(goal["b"])
    with p.step("Locate cube") as s:
        reading = p.read("tracker")
        tracked = reading["objects"][part["tracker_id"]]
        x, y, z = p.mount_to_world(mount, tracked["position"])

    with p.step("Approach and grasp") as s:
        p.gripper(opening)
        p.move_to([x, clearance, z], speed=0.25)
        p.move_to([x, y - 0.004, z], speed=0.15)
        grip = p.gripper(part["grip_width_m"] - {gap / 1000})
        s.require("Both fingers in contact", grip["holding"])

    with p.step("Lift and carry") as s:
        lifted = p.move_to([x, clearance, z], speed=0.1)
        s.require("Held through lift", lifted["state"]["holding"])
        carried = p.move_to([tx, clearance, tz], speed={carry})
        s.require("Held through carry", carried["state"]["holding"])

    with p.step("Place and withdraw") as s:
        p.move_to([tx, ty - 0.004, tz], speed=0.12)
        p.gripper(opening)
        p.move_to([tx, clearance, tz], speed=0.15)

p.finish()
'''
    parse(source)
    return source


def command(args):
    try:
        from robot_env_protocol.adapters.armature.author import author

        limit = 8 * 1024 * 1024
        if args.report == Path("-"):
            raw = sys.stdin.buffer.read(limit + 1)
        else:
            with args.report.open("rb") as file:
                raw = file.read(limit + 1)
        if len(raw) > limit:
            raise ValueError("Pilot input exceeds 8 MiB.")
        status, result = author({"op": "pilotSkill", "report": json.loads(raw)}, home=args.armature)
        if status:
            raise ValueError(result["errors"][0]["message"])
        skill = result["skill"]
        policy = compile_policy(skill)
        metadata = {**skill, "reportHash": hashlib.sha256(raw).hexdigest(),
                    "policyHash": hashlib.sha256(policy.encode()).hexdigest()}
        if args.out == Path("-"):
            print(json.dumps({"ok": True, "source": policy, "skill": metadata}))
            return 0
        args.out.mkdir(parents=True)
        (args.out / "policy.py").write_text(policy, encoding="ascii")
        (args.out / "skill.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf8")
        print(json.dumps({"ok": True, "policy": str(args.out / "policy.py"), "skill": metadata}))
        return 0
    except (BackendError, OSError, ValueError, RecursionError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}))
        return 2
