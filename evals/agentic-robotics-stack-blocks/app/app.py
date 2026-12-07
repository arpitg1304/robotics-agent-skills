"""stack-blocks on armature-panda-bench: stack the blocks on the target, bottom-up in target
order, then retract. Everything robot specific comes from the device descriptors; everything
task specific from rig.task["layout"]."""

import json
import math
import os

from drivers import Arm, Gripper, Tracker, dist, move_linear
from steps import StepLog

HERE = os.path.dirname(os.path.abspath(__file__))


def r4(v):
    return [round(x, 4) for x in v]


def run(rig):
    arm, gripper, tracker = Arm(rig), Gripper(rig), Tracker(rig)
    layout = rig.task["layout"]
    clearance = layout["clearance_height_m"]
    home = layout["home_tcp"]
    parts = {p["name"]: p for p in layout["parts"]}
    targets = {t["name"]: t["position"] for t in layout["targets"]}
    # Tower order: goal relations sorted by the height (y, world up) of their target.
    goals = sorted(layout["goal"], key=lambda g: targets[g["b"]][1])

    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    path = os.path.join(HERE, "logs", f"steps-seed{rig.task.get('seed')}.jsonl")
    open(path, "w").close()

    def observe():
        g = gripper.state()
        return {"tcp": r4(arm.tcp()), "gripper": round(g["position"], 4),
                "object_detected": g["object_detected"]}

    log = StepLog(rig, observe, path=path)

    def locate(tid):
        objs, fresh, ticks = tracker.locate_all()
        if tid not in objs:
            return None
        rig.claim("object_position", id=tid, position=objs[tid])
        return objs[tid]

    for g in goals:
        part, goal = parts[g["a"]], targets[g["b"]]
        name, tid = part["name"], part["tracker_id"]

        with log.step(f"locate {name}", tracker_id=tid) as s:
            p = locate(tid)
            s.result["position"] = r4(p) if p else None
            if not s.expect("seen", p is not None):
                continue
        x, y, z = p

        with log.step(f"approach {name}", target=r4([x, clearance, z])) as s:
            gripper.open()
            err, ticks, _ = arm.move_to([x, clearance, z])
            s.result["ticks"] = ticks
            s.expect("tcp_converged", err < 0.004, error_m=round(err, 4))

        with log.step(f"descend {name}", target=r4([x, y, z])) as s:
            err, ticks = move_linear(arm, [x, y, z])
            s.result["ticks"] = ticks
            s.expect("tcp_converged", err < 0.003, error_m=round(err, 4))

        with log.step(f"grasp {name}") as s:
            holding = gripper.grasp()
            rig.claim("holding", id=tid if holding else None)
            s.result["holding"] = holding
            if not s.expect("object_between_jaws", holding,
                            opening=round(gripper.state()["position"], 4)):
                gripper.open()
                continue

        with log.step(f"lift {name}", target=r4([x, clearance, z])) as s:
            err, ticks = move_linear(arm, [x, clearance, z], step_m=0.04)
            p_obj = locate(tid)
            tcp = arm.tcp()
            offset = [a - b for a, b in zip(p_obj, tcp)]  # object centre relative to tool
            s.result.update(ticks=ticks, in_hand_offset=r4(offset), object=r4(p_obj))
            s.expect("tcp_converged", err < 0.004, error_m=round(err, 4))
            s.expect("still_holding", gripper.state()["object_detected"])
            s.expect("object_follows_tool", abs(p_obj[1] - y) > 0.1, object_y=round(p_obj[1], 4))

        tx, ty, tz = goal
        # Put the object's centre (not the tool) on the target: compensate the in-hand offset.
        place_tcp = [tx - offset[0], ty - offset[1], tz - offset[2]]
        with log.step(f"carry {name}", target=r4([place_tcp[0], clearance, place_tcp[2]])) as s:
            err, ticks, _ = arm.move_to([place_tcp[0], clearance, place_tcp[2]])
            s.result["ticks"] = ticks
            s.expect("tcp_converged", err < 0.004, error_m=round(err, 4))
            s.expect("still_holding", gripper.state()["object_detected"])

        with log.step(f"lower {name}", target=r4(place_tcp), goal=goal) as s:
            err, ticks = move_linear(arm, place_tcp)
            s.result["ticks"] = ticks
            s.expect("tcp_converged", err < 0.003, error_m=round(err, 4))

        with log.step(f"release {name}") as s:
            ticks = gripper.open()
            s.result["ticks"] = ticks
            s.expect("released", not gripper.state()["object_detected"])

        with log.step(f"withdraw {name}") as s:
            t = arm.tcp()
            err, ticks = move_linear(arm, [t[0], clearance, t[2]], step_m=0.04)
            p_obj = locate(tid)
            s.result["object"] = r4(p_obj)
            e = [a - b for a, b in zip(p_obj, goal)]
            s.result["placement_error_xyz"] = r4(e)
            s.expect("placed_near_goal", dist(p_obj, goal) < 0.01, error_m=round(dist(p_obj, goal), 4))

    with log.step("retract", target=home) as s:
        err, ticks, _ = arm.move_to(home)
        s.expect("tcp_converged", err < 0.004, error_m=round(err, 4))
