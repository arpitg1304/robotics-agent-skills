# Failure reports and frame geometry

## Geometry in the object's frame

Most tabletop tasks only need a planar frame: a position and a yaw about the vertical axis.
These helpers express a point relative to an object or target. Set `up` to the vertical axis of
your world (`rah` uses y-up; most ROS setups use z-up).

```python
import math

AXES = {"y": (0, 2), "z": (0, 1)}  # for each "up" axis: the two horizontal axes (first, second)


def in_frame(point, origin, yaw, up="z"):
    """Express `point` in a frame at `origin`, rotated by `yaw` (radians) about the up axis.

    Yaw is measured from the first horizontal axis toward the second (x toward y when z is
    up; x toward z when y is up). Returns (along, across, height): along the frame's own
    first axis, across it, and above the origin.
    """
    a, b = AXES[up]
    h = {"y": 1, "z": 2}[up]
    da, db = point[a] - origin[a], point[b] - origin[b]
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * da + s * db, -s * da + c * db, point[h] - origin[h])


def yaw_error(yaw_a, yaw_b, symmetry=math.pi):
    """Smallest difference between two yaws, for a part with the given rotational symmetry
    (pi for a rectangular block, pi/2 for a square one)."""
    d = (yaw_a - yaw_b) % symmetry
    return min(d, symmetry - d)
```

Example: the block's final position relative to its target, and the tool's offset from the
block at grasp time.

```python
along, across, up_err = in_frame(block_final, target_pos, target_yaw, up="y")
print(f"placed {along*1000:+.1f} mm along, {across*1000:+.1f} mm across, {up_err*1000:+.1f} mm high")

along, across, _ = in_frame(tcp_at_grasp, block_at_grasp, block_yaw_at_grasp, up="y")
print(f"grasped {along*1000:+.1f} mm along the block, {across*1000:+.1f} mm across")
```

If the placement error matches the in-hand offset, the fix is in the grasp (or in compensating
for the measured offset), not in the place step.

## A failure report that supports repair

Whatever produces the report (a harness, a script, you), include:

1. **Header:** task, contract version, program version (a hash of its source), rig record
   version, which trials (development only).
2. **Summary table:** one row per trial: trial id, outcome, the step it failed in, steps
   completed, duration, how it ended (budget, safety stop, completion).
3. **Per failing trial,** in step order: each step's status, duration, expectation checks with
   their numbers, and state on entry and exit. For the first failed step, add the geometry in
   object and target frames, and the nearest other object (for collisions).
4. **Belief checks:** claims against the truth or the verifier, with the largest error.
5. **Previous attempts:** one line each: what changed, the result on the same trials, and
   whether the explanation was confirmed by measurement or is still unverified.

Keep held-out results out of this report. It is for development.

## Reading a rah report

`runs/<run>/report.json` and `episode-<seed>.trace.jsonl` carry most of this already:

- per-episode `outcome`, `progress` (stages reached), `last_mark`, `goal` relations;
- `events`: when each relation became true or false and during which mark;
- `beliefs`: claims scored against ground truth (`wrong`, `max_position_error_m`);
- `safety_violation`: axis, step and mark.

The trace has joint, tool and object positions every few ticks, so the in-frame geometry above
can be computed at any mark. `runs/ledger.jsonl` ties each run to the app's source hash and
your note, which is the record of attempts.
