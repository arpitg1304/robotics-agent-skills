# A grasp and place routine with its checks (`rah` policies)

Each phase is a step; each step says what it expected. `locate` is the perception routine from
`policy-perception`. Speeds and offsets here are starting points to measure, not answers:
`GRIP_EXTRA_M` in particular decides whether a held part stays put, and the sweep below is how
to choose it.

```python
from rah import policy as p

GRIP_EXTRA_M = 0.001      # how far the jaw closes past first contact: measure it (see the sweep)


def pick(ctx, name, centre):
    """Grasp `name` at its measured centre. Returns the tool-to-part offset."""
    x, y, z = centre
    gripper, clearance = ctx.devices["gripper"], ctx.layout["clearance_height_m"]

    with p.step(f"approach {name}", above=[x, clearance, z]) as s:
        p.gripper(gripper["open"])                       # or a narrower opening near neighbours
        r = p.move_to([x, clearance, z])
        s.check("converged", r["converged"], error_m=r["error_m"])
        s.check("reachable", r["ik_residual_max_m"] < 0.005, residual_m=r["ik_residual_max_m"])

    with p.step(f"descend to {name}") as s:
        r = p.move_to([x, y, z], speed=0.1)
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"grasp {name}") as s:
        r = p.close_until_contact(increment=0.002, extra=GRIP_EXTRA_M)
        s.result["contact_at"] = r["contact_at"]         # compare with the part's width
        s.require("holding", r["state"]["holding"])      # nothing caught: stop here
        tcp = r["state"]["tcp"]
        offset = [tcp[i] - centre[i] for i in range(3)]  # tool relative to the part

    with p.step(f"lift {name}") as s:
        r = p.move_to([x, clearance, z], speed=0.1)
        s.require("still holding", r["state"]["holding"])
    return offset


def place(ctx, name, target, offset, carry_height):
    with p.step(f"carry {name}", to=target, height=carry_height) as s:
        here = p.state()["tcp"]
        p.move_to([here[0], carry_height, here[2]])                  # up
        r = p.move_to([target[0] + offset[0], carry_height, target[2] + offset[2]])   # across
        s.require("still holding", r["state"]["holding"])
        s.check("reachable", r["ik_residual_max_m"] < 0.005, residual_m=r["ik_residual_max_m"])

    with p.step(f"lower {name}") as s:
        r = p.move_to([target[i] + offset[i] for i in range(3)], speed=0.06)   # the part on the target
        s.check("converged", r["converged"], error_m=r["error_m"])

    with p.step(f"release {name}") as s:
        p.gripper(ctx.devices["gripper"]["open"])
        p.wait(0.2)                                                  # let the part settle
        r = p.move_to([target[0] + offset[0], carry_height, target[2] + offset[2]], speed=0.15)
        s.check("released", not r["state"]["holding"])
```

## Sweep the grip setting once, then fix it

```python
SWEEP_M = [0.0, 0.0005, 0.001, 0.002, 0.003]

def grip_extra(ctx):
    """Experiment run only: one value per trial. Remove before the confirming run."""
    return SWEEP_M[ctx.task["seed"] % len(SWEEP_M)]
```

In the sweep run, record for every grasp the opening at contact and the part's offset from the
tool after the lift and before lowering (from the trace on a simulator, from a wrist camera or
a second look on hardware). The working window can be a millimetre wide (the `rah` API
reference gives numbers for its simulator), and it moves when the grasp height, the speed or
the part changes. So measure it for the policy you have, then delete the sweep and confirm with
a uniform run.

## Carry height from what is on the table

```python
def carry_height(ctx, obstacles_top_y, held_part):
    """Clear the tallest obstacle on the route with the held part hanging below the tool."""
    below_tool = held_part["height_m"]            # worst case: grasped near its top
    return max(ctx.layout["clearance_height_m"], obstacles_top_y + below_tool + 0.02)
```

Measure `obstacles_top_y` from perception (the highest point of the segments on the route), and
check the result is reachable: if `ik_residual_max_m` grows at that height, the arm cannot
carry there, and the plan needs another route or order, not a lower margin.

## What to measure when it goes wrong

| Symptom | Measure |
| --- | --- |
| Nothing caught | Tool-to-part offset at the end of the descent; jaw opening at contact vs part width |
| Part lost during lift or carry | In-hand offset right after the lift and before lowering; drift per millimetre moved |
| Placed off target | Offset used vs offset re-measured before lowering; release height above the surface |
| A placed part moved | Which step, and what was nearest to it: jaw, held part or tool body |
| Move did not converge | IK residual along the path; joint limits; speed |
