"""Pick and place from an object tracker, written as a code policy.

Runs on the bench rigs (armature-panda-bench, armature-so101-bench), whose tracker reports
object positions in its own mounted frame, below the control rate, with noise. The same policy
format as the camera example: named steps, each with its checks.

    rah run    examples/tracker_pick_place/policy.py --rig armature-panda-bench --task transfer-blocks
    rah verify examples/tracker_pick_place/policy.py --rig armature-panda-bench --task transfer-blocks
    rah live   examples/tracker_pick_place/policy.py --rig armature-panda-bench --task transfer-blocks
"""

from rah import policy as p

GRASP_BELOW_CENTRE_M = 0.004
PLACED_TOLERANCE_M = 0.015


def locate(ctx, name, step, samples=3):
    """World position of a part, averaged over fresh tracker samples."""
    tracker = ctx.devices["tracker"]
    part = ctx.part(name)
    total, taken, last_stamp = [0.0, 0.0, 0.0], 0, None
    for _ in range(samples * 6):
        sample = p.read("tracker")
        if sample["stamp"] != last_stamp:  # slow sensor: only count new samples
            last_stamp = sample["stamp"]
            seen = next((o for o in sample["objects"] if o["id"] == part["tracker_id"]), None)
            step.require(f"{name} tracked", seen is not None)
            world = p.mount_to_world(tracker["mount"], seen["position"])  # tracker frame -> world
            total = [a + b for a, b in zip(total, world)]
            taken += 1
            if taken == samples:
                break
        p.wait(1 / tracker["rate_hz"])
    step.require("fresh samples", taken == samples, taken=taken)
    centre = [v / samples for v in total]
    step.show_point(name, centre)
    p.claim("object_position", id=part["tracker_id"], position=centre)
    return centre


def transfer(ctx, name, target, attempt):
    """Pick `name` and place it on `target`. Returns the measured placement error in metres."""
    gripper, clearance = ctx.devices["gripper"], ctx.layout["clearance_height_m"]
    tag = name if attempt == 1 else f"{name} (retry)"

    with p.step(f"locate {tag}") as s:
        x, y, z = locate(ctx, name, s)
        s.result["centre"] = [round(v, 4) for v in (x, y, z)]

    with p.step(f"approach {tag}", above=[x, clearance, z]) as s:
        p.gripper(gripper["open"])
        r = p.move_to([x, clearance, z], speed=0.25)
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"descend to {tag}") as s:
        r = p.move_to([x, y - GRASP_BELOW_CENTRE_M, z], speed=0.15)
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"grasp {tag}") as s:
        r = p.close_until_contact(increment=0.002, extra=0.001)
        s.result["contact_at"] = r["contact_at"]
        s.require("holding", r["state"]["holding"])
        p.claim("holding", id=ctx.part(name)["tracker_id"])
        tcp = r["state"]["tcp"]
        offset = [tcp[i] - (x, y, z)[i] for i in range(3)]  # tool relative to the part's centre

    with p.step(f"lift {tag}") as s:
        r = p.move_to([x, clearance, z], speed=0.1)
        s.require("still holding", r["state"]["holding"])

    with p.step(f"carry {tag}", to=target) as s:
        r = p.move_to([target[0] + offset[0], clearance, target[2] + offset[2]], speed=0.2)
        s.require("still holding", r["state"]["holding"])

    with p.step(f"lower {tag}") as s:
        r = p.move_to([target[i] + offset[i] for i in range(3)], speed=0.06)
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"release {tag}") as s:
        p.gripper(gripper["open"])
        r = p.move_to([target[0] + offset[0], clearance, target[2] + offset[2]], speed=0.15)
        s.check("released", not r["state"]["holding"])

    with p.step(f"verify {tag}") as s:
        placed = locate(ctx, name, s)  # measure again; do not trust the intent
        error = p.horizontal_distance(placed, target)
        s.check("placed on target", error < PLACED_TOLERANCE_M, error_m=round(error, 4))
        return error


def main(ctx):
    for relation in (g for g in ctx.layout["goal"] if g["rel"] == "at"):
        name, target = relation["a"], ctx.target(relation["b"])
        for attempt in (1, 2):
            try:
                if transfer(ctx, name, target, attempt) < PLACED_TOLERANCE_M:
                    break
            except p.StepFailed:
                p.gripper(ctx.devices["gripper"]["open"])

    with p.step("finish"):
        p.move_to(ctx.layout["home_tcp"], speed=0.3)


p.run(main)
