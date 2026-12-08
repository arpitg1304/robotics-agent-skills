# The perception pipeline on `rah` camera rigs

Camera rigs (`armature-panda-cameras`, `armature-so101-cameras`) have an `overhead` and a
`wrist` RGB-D camera and no tracker. `p.look()` returns the image, metric depth, calibration
and anonymous segments: 0 background, 1 robot, 2 scenery, 10+ one ID per movable object,
shuffled per episode.

## Locate named parts

```python
from rah import policy as p

PARK = [-0.2, 0.45, 0.0]      # a tool position that clears the camera's view: per rig, measured


def touches_robot(view, segment, margin=3):
    """True when a robot pixel (segment 1) lies inside the part's image box grown by `margin`."""
    u0, v0, u1, v1 = segment.bbox()
    return any(view.segments[v * view.width + u] == 1
               for v in range(max(0, v0 - margin), min(view.height, v1 + margin + 1))
               for u in range(max(0, u0 - margin), min(view.width, u1 + margin + 1)))


def locate(ctx, names, step):
    """World-frame centre of each named part, from the overhead camera."""
    parts = {n: ctx.part(n) for n in names}
    r = p.move_to(PARK, speed=0.4)                                    # the arm out of the camera's view
    step.check("parked", r["converged"], error_m=round(r["error_m"], 4))
    view = p.look("overhead")
    found = p.assign_by_colour(p.objects(view), {n: parts[n]["appearance"]["rgb_hex"] for n in names})
    centres = {}
    for name, (segment, hue) in found.items():
        step.require(f"{name} visible", segment is not None)          # "not found" is a result
        step.require(f"{name} clear of the arm", not touches_robot(view, segment))
        step.check(f"{name} hue matches", hue < 25, hue_diff=round(hue, 1))
        box = p.fit_box(segment.top_points())                         # the top face only
        centre = [box.centre[0], box.upper[1] - parts[name]["height_m"] / 2, box.centre[2]]
        width = max(box.size[0], box.size[2])
        step.check(f"{name} size plausible", width < parts[name]["grip_width_m"] * 1.6, width_m=round(width, 4))
        step.show_point(name, centre)                                  # drawn on the keyframes
        p.claim("object_position", id=int(name.split("_")[-1]), position=centre)
        centres[name] = centre
    return centres
```

`PARK` is a tool position from which the arm covers none of the work area. The home pose is
usually not one. The API reference lists what is known per rig; otherwise try two or three
candidates on the first run (pulled back toward the arm's base, swung to either side), keep the
one where no part touches the robot, and keep a second as a fallback.

## Why each line is there

| Line | Without it |
| --- | --- |
| Park, then `look`, then require the part clear of the arm | The arm hides parts of the scene; a hidden part's segment is small or missing, and its centroid is wrong by centimetres. A soft size check lets a sliver through; the `require` does not |
| `assign_by_colour` (hue, one segment per name) | Nearest-RGB matching gives two names the same segment when rendered colours are washed out |
| `require(... visible)` and the hue check | The best wrong candidate is used silently |
| `top_points()` then `fit_box` | A centroid of all visible points sits toward the camera-facing side and too high or low |
| Height from `box.upper` minus half the part height | The grasp height depends on which side faces were visible |
| Size check | A merged or partly hidden segment passes as a part |
| `claim` | A perception error cannot be told apart from a motion error in the report |

## Measuring where the arm is out of view

```python
def robot_pixels_over_workspace(view, box_uv):
    u0, v0, u1, v1 = box_uv
    return sum(1 for v in range(v0, v1) for u in range(u0, u1) if view.segments[v * view.width + u] == 1)
```

Try a few tool positions in a first run and keep one from which every part is fully visible
(the object segments all have similar pixel counts). Do this once per rig, not per task.

## Checking a transform

```python
u, v = view.world_to_pixel(ctx.target("target_0"))    # should land on the target in the image
```

If a known world point does not project where it is in the image, fix the frames before
anything else.

## The wrist camera

`p.look("wrist")` sees from the tool. Use it to refine a grasp when the overhead estimate is
not good enough, or to check what is between the jaws. Its pose changes with the arm, so use
the `world_from_optical` that came with that image.
