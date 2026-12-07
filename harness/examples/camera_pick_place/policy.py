"""Camera-based pick and place, written as a code policy for `rah live`.

Runs on the camera rigs (armature-panda-cameras, armature-so101-cameras) for tasks whose goal is
a set of at(object, target) relations. Perception is real: unlabelled segments from an RGB-D
camera, identified by hue, back-projected to the world, with the top face's box centre as the
estimate. Every phase is a named step with the checks that say whether it did its job.

    rah live --rig armature-panda-cameras --task transfer-blocks examples/camera_pick_place/policy.py
"""

from rah import policy as p

PARK = [-0.2, 0.45, 0.0]  # tool position that keeps the arm out of the overhead camera's view
GRASP_BELOW_CENTRE_M = 0.004
PLACED_TOLERANCE_M = 0.015


def locate(ctx, names, step):
    """Look from the overhead camera and estimate each named part's centre in the world."""
    parts = {n: ctx.part(n) for n in names}
    view = p.look("overhead")
    found = p.assign_by_colour(p.objects(view), {n: parts[n]["appearance"]["rgb_hex"] for n in names})
    centres = {}
    for name, (segment, hue) in found.items():
        step.require(f"{name} visible", segment is not None)
        step.check(f"{name} hue matches", hue < 25, hue_diff=round(hue, 1))
        box = p.fit_box(segment.top_points())
        height = parts[name]["height_m"]
        centre = [box.centre[0], box.upper[1] - height / 2, box.centre[2]]
        width = max(box.size[0], box.size[2])
        step.check(f"{name} top face plausible", width < parts[name]["grip_width_m"] * 1.6, width_m=round(width, 4))
        step.show_point(name, centre)
        p.claim("object_position", id=int(name.split("_")[-1]), position=centre)
        centres[name] = centre
    return centres


def transfer(ctx, name, target, attempt):
    """Pick `name` and place it on `target`. Returns the measured placement error in metres."""
    layout, gripper = ctx.layout, ctx.devices["gripper"]
    clearance = layout["clearance_height_m"]
    tag = name if attempt == 1 else f"{name} (retry)"

    with p.step(f"clear view for {tag}") as s:
        r = p.move_to(PARK, speed=0.4)
        s.check("parked", r["converged"], error_m=round(r["error_m"], 4),
                ik_residual_m=round(r["ik_residual_max_m"], 4))

    with p.step(f"locate {tag}") as s:
        x, y, z = locate(ctx, [name], s)[name]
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
        p.claim("holding", id=int(name.split("_")[-1]))
        tcp = r["state"]["tcp"]
        offset = [tcp[i] - (x, y, z)[i] for i in range(3)]  # tool relative to the part's centre

    # Lift and lower slowly: a held part creeps in the jaws with speed, and a part that has
    # crept is pressed into the bench and jumps sideways on release.
    with p.step(f"lift {tag}") as s:
        r = p.move_to([x, clearance, z], speed=0.1)
        s.require("still holding", r["state"]["holding"])

    with p.step(f"carry {tag}", to=target) as s:
        r = p.move_to([target[0] + offset[0], clearance, target[2] + offset[2]], speed=0.2)
        s.require("still holding", r["state"]["holding"])
        s.show_point("target", target, "#ff4dd2")

    with p.step(f"lower {tag}") as s:
        r = p.move_to([target[i] + offset[i] for i in range(3)], speed=0.06)
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"release {tag}") as s:
        p.gripper(gripper["open"])
        r = p.move_to([target[0] + offset[0], clearance, target[2] + offset[2]], speed=0.15)
        s.check("released", not r["state"]["holding"])

    with p.step(f"verify {tag}") as s:
        p.move_to(PARK, speed=0.4)
        placed = locate(ctx, [name], s)[name]
        error = p.horizontal_distance(placed, target)
        s.show_point("target", target, "#ff4dd2")
        s.check("placed on target", error < PLACED_TOLERANCE_M, error_m=round(error, 4))
        return error


def main(ctx):
    for relation in (g for g in ctx.layout["goal"] if g["rel"] == "at"):
        name, target = relation["a"], ctx.target(relation["b"])
        for attempt in (1, 2):  # one retry, decided by the camera check, not by hope
            try:
                if transfer(ctx, name, target, attempt) < PLACED_TOLERANCE_M:
                    break
            except p.StepFailed:
                p.gripper(ctx.devices["gripper"]["open"])  # lost or never caught: start over

    with p.step("finish"):
        p.move_to(ctx.layout["home_tcp"], speed=0.3)


p.run(main)
