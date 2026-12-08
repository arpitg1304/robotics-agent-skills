"""Stack blocks from the overhead camera, written as a code policy by a coding agent.

Three blocks start in a row; stack them at the target location in goal order, bottom up.
Blocks are identified by colour and located from the top face of their depth points, with the
arm moved out of the camera's view first. Everything robot or task specific is read from ctx.

The agent wrote it in three development runs on seeds 1-5: the first found the arm hiding the
middle block and the blocks sinking in the jaws, the second swept the grip setting, the third
confirmed one setting for every seed. It was then tidied for reading; the logic is unchanged.

    rah run    examples/camera_stack/policy.py --rig armature-panda-cameras --task stack-blocks
    rah verify examples/camera_stack/policy.py --rig armature-panda-cameras --task stack-blocks
    rah live   examples/camera_stack/policy.py --rig armature-panda-cameras --task stack-blocks
"""

import math

from rah import policy as p

TRANSIT_SPEED = 0.30
FINE_SPEED = 0.12
MAX_ATTEMPTS = 3
# How far the jaw closes past the part's grip width. Measured, not guessed: in a sweep of
# 0.5-3 mm, 1.5 mm let the held block sink least during the carry on this rig.
SQUEEZE_M = 0.0015


def log(*args):
    print(*args, flush=True)


# --- perception --------------------------------------------------------------------------------


def touches_robot(seg, view, reach=2):
    """True if robot pixels lie within `reach` pixels of the segment: the arm may hide part of it."""
    w, h, ids = view.width, view.height, view.segments
    for i in seg.pixels:
        u, v = i % w, i // w
        for du, dv in ((reach, 0), (-reach, 0), (0, reach), (0, -reach), (1, 0), (-1, 0), (0, 1), (0, -1)):
            uu, vv = u + du, v + dv
            if not (0 <= uu < w and 0 <= vv < h):
                return True  # cut by the image border
            if ids[vv * w + uu] == 1:
                return True
    return False


def locate(ctx, names):
    """Overhead look. Returns {name: {centre, top, extent, size, hue, clear}} for the blocks found.
    The centre is the centroid of the top face (all pixels, no erosion: eroding removes the far
    edge of the top face but not the near one, which biases the centre towards the camera)."""
    view = p.look("overhead")
    segs = p.objects(view)
    wanted = {n: ctx.part(n)["appearance"]["rgb_hex"] for n in names}
    assigned = p.assign_by_colour(segs, wanted)
    found = {}
    for name, (seg, hue) in assigned.items():
        if seg is None or hue > 30:
            continue
        points = seg.top_points(0.003)
        if len(points) < 8:
            continue
        box = p.fit_box(points, trim=0.0)
        mean = p.centroid(points)
        heights = sorted(q[1] for q in points)
        top = heights[len(heights) // 2]
        height = ctx.part(name)["height_m"]
        found[name] = {
            "centre": [mean[0], top - height / 2, mean[2]],
            "box_centre": [box.centre[0], box.centre[2]],
            "top": top,
            "extent": [box.size[0], box.size[2]],
            "size": seg.size,
            "hue": round(hue, 1),
            "clear": not touches_robot(seg, view),
        }
    return found, view


# --- goal --------------------------------------------------------------------------------------


def placements(ctx):
    """[(part name, placed centre)] sorted bottom up, from the goal relations."""
    part_names = {q["name"] for q in ctx.layout["parts"]}
    target_names = {t["name"] for t in ctx.layout["targets"]}
    place = {}
    pending = list(ctx.layout["goal"])
    for _ in range(len(pending) + 1):
        rest = []
        for g in pending:
            a, b = g.get("a"), g.get("b")
            if a not in part_names:
                continue
            if b in target_names:
                place[a] = list(ctx.target(b))
            elif b in place:  # a rests on part b
                base = place[b]
                place[a] = [base[0], base[1] + ctx.part(b)["height_m"] / 2 + ctx.part(a)["height_m"] / 2, base[2]]
            else:
                rest.append(g)
        pending = rest
    return sorted(place.items(), key=lambda item: item[1][1])


# --- motion ------------------------------------------------------------------------------------


def transit(s, label, position, speed=TRANSIT_SPEED):
    r = p.move_to(position, speed=speed, tolerance=0.012, settle_s=0.3)
    s.result[label] = {"error_m": r["error_m"], "ik": r["ik_residual_max_m"], "step": r["state"]["step"]}
    s.check(label + " reachable", r["ik_residual_max_m"] < 0.01, ik=r["ik_residual_max_m"])
    return r


def fine(s, label, position, speed=FINE_SPEED):
    r = p.move_to(position, speed=speed, tolerance=0.003, settle_s=1.0)
    s.result[label] = {"error_m": r["error_m"], "ik": r["ik_residual_max_m"], "step": r["state"]["step"],
                       "tcp": r["state"]["tcp"]}
    s.check(label + " converged", r["converged"], error_m=r["error_m"], ik=r["ik_residual_max_m"])
    return r


def survey(ctx, names, s, best):
    """Move the arm out of the overhead camera's view and look, trying further poses until
    every block has a sighting that the arm does not touch. Updates `best` in place."""
    ws = ctx.safety["workspace"] if ctx.safety else None
    base_x = ctx.devices["arm"]["frames"]["base"]["xyz"][0]
    home = ctx.layout["home_tcp"]
    high = home[1] + 0.13
    candidates = [
        [base_x + 0.2, high, home[2]],        # folded back towards the base
        [home[0], high, home[2] + 0.42],      # off to one side
        [home[0], high, home[2] - 0.42],      # off to the other
    ]
    for k, pose in enumerate(candidates):
        if ws:
            pose = [min(max(pose[i], ws["min"][i] + 0.03), ws["max"][i] - 0.03) for i in range(3)]
        r = transit(s, f"view {k}", pose)
        seen, _ = locate(ctx, names)
        s.result[f"seen {k}"] = seen
        for name, est in seen.items():
            if est["clear"] and (name not in best or not best[name]["clear"] or est["size"] > best[name]["size"]):
                best[name] = est
            elif name not in best:
                best[name] = est
        if all(n in best and best[n]["clear"] for n in names):
            break
    return best


def main(ctx):
    layout = ctx.layout
    grip = ctx.devices["gripper"]
    squeeze = SQUEEZE_M

    order = placements(ctx)
    names = [n for n, _ in order]
    index = {q["name"]: i for i, q in enumerate(layout["parts"])}
    home = layout["home_tcp"]

    with p.step("plan", order=order) as s:
        s.result["squeeze"] = squeeze
        s.require("goal understood", len(order) == len(layout["goal"]) and len(order) > 0, goal=layout["goal"])

    belief = {}
    with p.step("survey blocks") as s:
        survey(ctx, names, s, belief)
        s.result["belief"] = belief
        s.result["step"] = p.state()["step"]
        for name, est in belief.items():
            p.claim("object_position", id=index[name], position=est["centre"])
            s.show_point(name, est["centre"])
        s.require("all blocks found", all(n in belief for n in names), found=list(belief))
        s.check("all blocks clear of the arm", all(belief[n]["clear"] for n in names))

    tower_top = 0.0
    done = set()
    for name, goal_pos in order:
        part = ctx.part(name)
        height, width = part["height_m"], part["grip_width_m"]
        pre_open = min(grip["open"], width + 0.024)
        grip_at = max(grip["lower"], width - squeeze)
        placed = False
        for attempt in range(MAX_ATTEMPTS):
            tag = name if attempt == 0 else f"{name} (retry {attempt})"

            with p.step(f"relocate {tag}") as s:
                seen, _ = locate(ctx, names)   # free: taken from wherever the arm is
                s.result["seen"] = seen.get(name)
                fresh = name in seen and seen[name]["clear"]
                if not fresh and attempt > 0:
                    survey(ctx, names, s, seen)
                    fresh = name in seen and seen[name]["clear"]
                    if name in seen:
                        belief[name] = seen[name]
                if fresh:
                    s.result["moved_m"] = p.horizontal_distance(seen[name]["centre"], belief[name]["centre"])
                    belief[name] = seen[name]
                s.result["fresh"] = fresh
                est = belief[name]
                p.claim("object_position", id=index[name], position=est["centre"])
                s.show_point(name, est["centre"])
            src = est["centre"]

            others_top = max([belief[n]["top"] for n in names if n != name and n not in done] + [0.0])
            obstacle = max(tower_top, others_top, est["top"])
            travel = obstacle + 0.06                  # empty gripper
            carry = obstacle + height / 2 + 0.035     # tcp height with the block in hand

            with p.step(f"approach {tag}", target=src) as s:
                now = p.state()["tcp"]
                if now[1] < travel - 0.01:
                    transit(s, "rise", [now[0], travel, now[2]])
                p.gripper(pre_open)
                transit(s, "above", [src[0], travel, src[2]])
                fine(s, "pre-grasp", [src[0], src[1] + height + 0.015, src[2]], speed=0.2)
                r = fine(s, "grasp pose", src)
                tcp = r["state"]["tcp"]
                s.check("over the block", p.horizontal_distance(tcp, src) < 0.003, d=p.horizontal_distance(tcp, src))

            with p.step(f"grasp {tag}", grip_at=grip_at) as s:
                p.gripper(grip_at)
                p.wait(0.2)
                st = p.state()
                if not st["holding"]:
                    r = p.close_until_contact(increment=0.0005, extra=0.0)
                    s.result["contact_at"] = r["contact_at"]
                    p.wait(0.2)
                    st = p.state()
                s.result["gripper"] = st["gripper"]
                s.result["holding"] = st["holding"]
                s.result["step"] = st["step"]
                held = bool(st["holding"])
                s.check("holding", held, width=width)
            if not held:
                with p.step(f"back off {tag}") as s:
                    p.gripper(pre_open)
                    transit(s, "rise", [src[0], travel, src[2]])
                continue
            p.claim("holding", id=index[name])
            # The jaw's -z finger is the fixed one: a part squeezed to `g` sits (width - g) / 2
            # towards +z of the tool point (measured from the trace during development).
            in_hand_z = (width - st["gripper"]) / 2

            with p.step(f"lift {tag}") as s:
                transit(s, "lift", [src[0], carry, src[2]], speed=0.2)
                st = p.state()
                s.result["holding"] = st["holding"]
                held = bool(st["holding"])
                s.check("still holding", held)
            if not held:
                with p.step(f"regrasp needed {tag}") as s:
                    p.gripper(pre_open)
                continue

            gx, gy, gz = goal_pos[0], goal_pos[1], goal_pos[2] - in_hand_z
            with p.step(f"carry {tag}", target=goal_pos) as s:
                transit(s, "above goal", [gx, max(carry, gy + height / 2 + 0.035), gz], speed=0.25)
                fine(s, "pre-place", [gx, gy + 0.015, gz], speed=0.2)
                fine(s, "place pose", [gx, gy + 0.001, gz], speed=0.06)
                st = p.state()
                s.result["holding"] = st["holding"]
                s.check("still holding", bool(st["holding"]))

            with p.step(f"release {tag}") as s:
                p.gripper(grip["open"])
                st = p.state()
                s.result["gripper"] = st["gripper"]
                s.result["step"] = st["step"]
                transit(s, "retreat", [gx, gy + height + 0.05, gz], speed=0.2)
            placed = True
            done.add(name)
            tower_top = max(tower_top, goal_pos[1] + height / 2)
            break
        if not placed:
            log("GAVE UP", name)
            break

    with p.step("retract") as s:
        now = p.state()["tcp"]
        transit(s, "rise", [now[0], max(home[1], now[1]), now[2]])
        transit(s, "home", home)

    with p.step("final look") as s:
        seen, _ = locate(ctx, names)
        s.result["seen"] = seen
        for name, goal_pos in order:
            if name in seen:
                s.check(f"{name} at goal", math.dist(seen[name]["centre"], goal_pos) < 0.01,
                        d=math.dist(seen[name]["centre"], goal_pos))


p.run(main)
