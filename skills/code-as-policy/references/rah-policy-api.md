# `rah.policy` reference

A policy is a Python program run by `rah`. It talks to the harness, which owns the
simulator, inverse kinematics, limits, safety and the evaluator. Standard library only.

```bash
rah run    policy.py --rig <rig> --task <task>     # dev seeds, fast, no window
rah live   policy.py --rig <rig> --task <task>     # watched step by step in a browser page
rah verify policy.py --rig <rig> --task <task>     # held-out seeds
```

The same file runs all three ways and on both kinds of rig: bench rigs with a tracker (no
browser needed, about a second per episode) and camera rigs (a headless browser renders the
images, a few seconds per episode).

## Lifecycle

| Call | Purpose |
| --- | --- |
| `p.run(main)` | Calls `main(ctx)`, exits cleanly if the episode ends mid-policy, then keeps the simulation stepping until the episode ends. Use this as the last line. |
| `p.connect()` | The context alone, if you do not use `run` |
| `p.finish()` | Step until the episode ends and exit (what `run` does after `main`) |
| `p.state()` | `{step, stamp, done, tcp [x,y,z], joints, gripper, holding}` |

`ctx.layout` has `goal` (relations such as `{"rel": "at", "a": "object_0", "b": "target_0"}`),
`targets` (`name`, `position` = the object's centre when placed), `parts` (`name`, `height_m`,
`grip_width_m`, `appearance: {colour, rgb_hex}`), `clearance_height_m`, `home_tcp` and
`tolerance` (`at_m`, `on_vertical_m`, `on_lateral_m`: how close counts as placed).
`ctx.part(name)`, `ctx.target(name)`, `ctx.devices` (descriptors: gripper `open`/`closed`,
units, limits) and `ctx.safety` (workspace envelope) are also there.

Success is judged with every goal relation holding, the gripper open and the parts at rest;
the episode ends the moment that is true, and any primitive then raises `p.EpisodeOver`
(`run` handles it). `at(object, target)` holds when the object's centre is within
`tolerance.at_m` of the target position (18 mm unless the task sets it), so a part that starts
inside that distance already counts as placed, and an episode can end as a success before the
policy has moved it. Some tasks scatter or cluster the parts, or vary their mass and friction,
per seed: read the instruction (`rah show task <name>`).

## Facts about the simulated rigs

These cost a development run each to discover, so they are written down here:

- **At the home pose the arm hides the middle of the bench from the overhead camera.** A part
  there is missing or shows as a sliver, and its estimate is centimetres off. Move the tool
  back toward the arm's base before an overhead look (on the Panda, a tool position of
  `[-0.2, 0.45, 0.0]` clears the bench in about 25 steps), and accept a part only when no robot
  pixels touch its segment (`policy-perception`).
- **The gripper descriptor's `closed` is not a grasp setting, and not the jaw's limit.** It is
  a nominal closed position (the limits are `lower` and `upper`). Closing a part to `closed`
  can squeeze it too hard, or not reach a part narrower than it. Use `p.close_until_contact`,
  which stops at `closed` unless you pass `limit`.
- **Some rigs degrade their cameras** (`rah show rig <name>`: `peripherals.cameras.noise`):
  depth noise that grows with range, an offset shared by a whole capture, holes (most on
  edges), ragged segment boundaries and missed object pixels, different on every look.
- **Grip is a narrow window here.** How far the jaw closes past first contact decides whether
  a held part stays put, sinks in the jaws or is squeezed out. With the Panda reference policy
  on 20 seeds of `stack-blocks`: 0 mm past contact 2/20, 1 mm 19/20, 3 mm 8/20. The window
  moves with grasp height and speed, so measure it for your policy (`policy-motion`).
- **A look costs no simulation steps;** moving to a better viewpoint does.
- **Runs are cheap, so use more seeds.** `--seeds 1 2 ... 20` on `rah run` takes seconds. The
  five listed dev seeds are a minimum, not a limit; the held-out seeds stay untouched.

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

On bench rigs there are no cameras; perception is the tracker:

| Call | Returns |
| --- | --- |
| `p.read("tracker")` | `{stamp, frame, objects: [{id, class, position, orientation}]}` in the tracker's own frame. It updates below the control rate: compare `stamp` to tell a fresh sample. |
| `p.mount_to_world(ctx.devices["tracker"]["mount"], position)` | That position in the world frame |
| `p.read("arm")`, `p.read("gripper")` | Raw device samples (`p.state()` is usually enough) |

A part's `tracker_id` is in `ctx.part(name)` on bench rigs only.

## Motion

| Call | Does |
| --- | --- |
| `p.move_to([x, y, z], speed=0.15, tolerance=0.004)` | Straight-line tool move with a fixed top-down tool, then waits to converge. Returns `reached`, `error_m`, `converged`, `ik_residual_max_m`, `state`. |
| `p.gripper(opening)` | Commands the jaw and waits until it stops |
| `p.close_until_contact(increment, extra)` | Closes in small steps until the jaw reports an object, then `extra` further. Returns `contact_at` (the opening at first contact; None only when the jaw finished closing on nothing) and `state`. The default `increment` is coarse (4 mm): pass 0.001 to 0.002 when the contact opening matters. |
| `p.wait(seconds)` | Lets the simulation run |
| `p.claim("object_position", id=<part index>, position=[x, y, z])`, `p.claim("holding", id=...)` | States a belief; the report scores it against ground truth, nothing is returned |

A large `ik_residual_max_m` means the target was out of reach: the arm went somewhere else.

## What a run writes

```text
runs/<run>/report.json                 per-episode outcome, goal relations, beliefs, policy_steps, first_failed_step, timing
runs/<run>/episode-<seed>/steps.jsonl  one record per step: inputs, result, checks, begin/end state
runs/<run>/episode-<seed>/keyframes/   overhead PNG before and after each step (when keyframes are on)
runs/<run>/episode-<seed>/trace.jsonl  joint, tool and object positions through the episode (developer only)
runs/<run>/episode-<seed>/policy.log   the policy's stdout and stderr
runs/ledger.jsonl                      every run: code digest, note, per-seed outcomes
```

Read `first_failed_step` and that step's record first.

**Blind runs** (`rah run ... --blind`, `rah verify ... --blind`) report what a real cell would:
per episode `success`, an outcome an operator could tell without ground truth (`success`,
`failed`, `app_error`, `safety_violation`, `out_of_budget`, `returned_early`), steps used,
the last step entered, `policy_steps`, and the policy's own logs. The trace keeps the robot's
joints, tool position and contact signal, but not object positions; goal errors, progress, the
relation timeline and belief scores are not reported. To learn why an episode failed, measure
it in the policy: look with the cameras after each placement and log what you see. The
evaluator's full data goes to `runs/.sealed/`, which is for whoever judges the result; a
developer working blind does not read it.

## Options

- `rah run` / `rah verify`: `--seeds` (run only), `--jobs N` (episodes side by side, default 4),
  `--keyframes` (camera rigs: save a camera image around every step; slower), `--frames` (save
  scene frames so `rah export` can animate), `--note` (goes to the ledger), `--timeout`.
- `rah live`: keyframes are on. `--step` starts paused (the page's Step button advances one
  policy step), `--speed` sets playback (0 = as fast as possible), `--seeds` and `--split`
  choose trials, `--headless` and `--record DIR` are for recording without a window.
- `rah export runs/<run> --out <dir>` writes one episode as a static replay page.

The simulator is ARMATURE: velocity-limited kinematic servos, approximate collision, ideal
pinhole RGB-D with perfect class-agnostic segmentation. Passing here shows the logic is sound,
not that it transfers to hardware.
