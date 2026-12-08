# `rah.policy` reference

A policy is a Python program run by `rah live`. It talks to the harness, which owns the
simulator, inverse kinematics, limits, safety and the evaluator. Standard library only.

## Lifecycle

| Call | Purpose |
| --- | --- |
| `p.run(main)` | Calls `main(ctx)`, exits cleanly if the episode ends mid-policy, then keeps the simulation stepping until the episode ends. Use this as the last line. |
| `p.connect()` | The context alone, if you do not use `run` |
| `p.finish()` | Step until the episode ends and exit (what `run` does after `main`) |
| `p.state()` | `{step, stamp, done, tcp [x,y,z], joints, gripper, holding}` |

`ctx.layout` has `goal` (relations such as `{"rel": "at", "a": "object_0", "b": "target_0"}`),
`targets` (`name`, `position` = the object's centre when placed), `parts` (`name`, `height_m`,
`grip_width_m`, `appearance: {colour, rgb_hex}`), `clearance_height_m` and `home_tcp`.
`ctx.part(name)`, `ctx.target(name)`, `ctx.devices` (descriptors: gripper `open`/`closed`,
units, limits) and `ctx.safety` (workspace envelope) are also there.

Success is judged with every goal relation holding, the gripper open and the parts at rest;
the episode ends the moment that is true, and any primitive then raises `p.EpisodeOver`
(`run` handles it).

## Steps

```python
with p.step("descend to object_0", target=[x, y, z]) as s:   # keyword arguments are the inputs
    r = p.move_to([x, y, z])
    s.result["error_m"] = r["error_m"]                       # anything worth reading later
    s.check("converged", r["converged"], error_m=r["error_m"])   # records; never raises
    s.require("above the bench", y > 0)                      # records; raises StepFailed if false
    s.show_point("grasp", [x, y, z])                         # drawn on the step's keyframes
```

A step ends `ok`, `check_failed` (a check was false), `failed` (a `require` was false) or
`error` (an exception). The harness records tool state and an overhead keyframe before and
after. `StepFailed` propagates: catch it where you have a recovery, otherwise the policy ends.

## Perception

| Call | Returns |
| --- | --- |
| `p.look("overhead" \| "wrist")` | A `View`: `rgb`, `depth` (metres along the optical axis, NaN = no hit), `segments`, `K`, `world_from_optical`, `width`, `height` |
| `p.objects(view, min_pixels=20)` | Segments of movable objects, largest first. IDs are anonymous and shuffled per episode. |
| `p.segments(view)` | All segments by ID: 0 background, 1 robot, 2 scenery, 10+ objects |
| `segment.size`, `.bbox()`, `.mean_colour()` | Pixel count, image box, mean RGB |
| `segment.eroded(radius)` | Without edge pixels, where depth mixes surfaces |
| `segment.world_points()` | Every valid-depth pixel back-projected to the world |
| `segment.top_points(band_m)` | Only the points near the segment's highest point: the top face |
| `p.assign_by_colour(segments, {name: hex})` | `{name: (segment or None, hue difference in degrees)}`, one segment per name |
| `p.hue_difference(rgb_a, rgb_b)`, `p.hue_saturation(rgb)` | Colour comparison that survives lighting |
| `p.fit_box(points)`, `p.centroid(points)` | Axis-aligned world box (`.centre`, `.size`, `.lower`, `.upper`); mean point |
| `view.pixel_to_world(u, v, z)`, `view.world_to_pixel(point)` | Calibration both ways |
| `p.horizontal_distance(a, b)`, `p.near(a, b, tol)` | Geometric checks |

World frame: +Y up, bench top at y = 0, metres.

## Motion

| Call | Does |
| --- | --- |
| `p.move_to([x, y, z], speed=0.15, tolerance=0.004)` | Straight-line tool move with a fixed top-down tool, then waits to converge. Returns `reached`, `error_m`, `converged`, `ik_residual_max_m`, `state`. |
| `p.gripper(opening)` | Commands the jaw and waits until it stops |
| `p.close_until_contact(increment, extra)` | Closes in small steps until the jaw reports an object, then `extra` further. Returns `contact_at` (None if nothing was caught) and `state`. |
| `p.wait(seconds)` | Lets the simulation run |
| `p.claim("object_position", id=<part index>, position=[x, y, z])`, `p.claim("holding", id=...)` | States a belief; the report scores it against ground truth, nothing is returned |

A large `ik_residual_max_m` means the target was out of reach: the arm went somewhere else.

## What a run writes

```text
runs/<run>/report.json                 per-episode outcome, goal relations, beliefs, policy_steps, first_failed_step
runs/<run>/episode-<seed>/steps.jsonl  one record per step: inputs, result, checks, begin/end state, keyframes
runs/<run>/episode-<seed>/keyframes/   overhead PNG before and after each step
runs/<run>/episode-<seed>/trace.jsonl  joint, tool and object positions through the episode (developer only)
runs/<run>/episode-<seed>/policy.log   the policy's stdout and stderr
runs/ledger.jsonl                      every run: code digest, note, per-seed outcomes
```

Read `first_failed_step` and that step's record first. `rah replay runs/<run>` re-simulates an
episode afterwards.

## Options

`--step` starts paused (the page's Step button advances one policy step), `--speed` sets
playback (0 = as fast as possible), `--headless` runs without a window, `--record DIR` saves
screenshots of the page, `--seeds` and `--split` choose trials, `--note` goes to the ledger.

The simulator is ARMATURE: velocity-limited kinematic servos, approximate collision, ideal
pinhole RGB-D with perfect class-agnostic segmentation. Passing here shows the logic is sound,
not that it transfers to hardware.
