"""Scene generation from task files, done by the harness so every backend gets plain settings.

A task's `scene` may ask for layouts and physics that a simulator's own randomisation does not
give:

    spawn: {kind: "scatter" | "cluster", region: {<robot>: {x: [lo, hi], z: [lo, hi]}}, ...}
    vary:  {friction: [lo, hi], padFriction: [lo, hi], mass: [lo, hi]}

`expand_scene` turns them into `spawnPositions`, `friction`, `padFriction` and `mass`, drawn from
the episode seed, so the same seed always gives the same scene on any backend. The random
generator is mulberry32, bit for bit as in JavaScript, so layouts match those the ARMATURE
bridge generated before this moved here.
"""

from __future__ import annotations

import math
from typing import Callable

VARIABLE_PHYSICS = ("friction", "padFriction", "mass")
SPAWN_KINDS = ("scatter", "cluster")
MASK = 0xFFFFFFFF


class SceneError(ValueError):
    """A task's scene settings cannot be expanded."""


def mulberry32(seed: int) -> Callable[[], float]:
    """The mulberry32 generator, matching its usual JavaScript form exactly."""
    state = seed & MASK

    def imul(a: int, b: int) -> int:
        return (a * b) & MASK

    def next_value() -> float:
        nonlocal state
        state = (state + 0x6D2B79F5) & MASK
        t = state
        t = imul(t ^ (t >> 15), t | 1)
        t ^= (t + imul(t ^ (t >> 7), t | 61)) & MASK
        return ((t ^ (t >> 14)) & MASK) / 4294967296

    return next_value


def _uniform(random: Callable[[], float], bounds) -> float:
    lo, hi = bounds
    return lo + (hi - lo) * random()


def _range(value, what: str) -> list[float]:
    if not (isinstance(value, list) and len(value) == 2 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in value)):
        raise SceneError(f"{what} must be 2 finite numbers.")
    return value


def place_parts(spawn: dict, robot: str, halves: list[float], targets: list[list[float]], random) -> list[list[float]]:
    """Part positions for a `spawn` setting: [x, 0, z] per part (the backend sets the height)."""
    region = (spawn.get("region") or {}).get(robot)
    if not region:
        raise SceneError(f"Task spawn.region has no entry for robot '{robot}'.")
    clear = spawn.get("clear_of_targets_m", 0.05)
    gap_range = spawn.get("gap_m", [0.02, 0.2])
    min_gap = gap_range[0] if spawn["kind"] == "cluster" else spawn.get("min_gap_m", 0.02)

    def inside(c, h):
        return (c[0] - h >= region["x"][0] and c[0] + h <= region["x"][1]
                and c[1] - h >= region["z"][0] and c[1] + h <= region["z"][1])

    def fits(c, i, placed):
        if not inside(c, halves[i]):
            return False
        if any(math.hypot(c[0] - t[0], c[1] - t[2]) < clear for t in targets):
            return False
        for k, q in enumerate(placed):
            reach = halves[i] + halves[k] + min_gap
            if not (abs(c[0] - q[0]) >= reach or abs(c[1] - q[1]) >= reach):
                return False
        return True

    def candidate(i, placed):
        if spawn["kind"] != "cluster" or not placed:
            return [_uniform(random, region["x"]), _uniform(random, region["z"])]
        # Next to a part already placed, along x or z, with a narrow gap: neighbours a jaw may hit.
        k = math.floor(random() * len(placed))
        along = halves[i] + halves[k] + _uniform(random, gap_range)
        side = _uniform(random, [-1, 1]) * spawn.get("jitter_m", 0.006)
        sign = -1 if random() < 0.5 else 1
        if random() < 0.5:
            return [placed[k][0] + sign * along, placed[k][1] + side]
        return [placed[k][0] + side, placed[k][1] + sign * along]

    for _ in range(400):
        placed: list[list[float]] = []
        for i in range(len(halves)):
            found = None
            for _ in range(200):
                c = candidate(i, placed)
                if fits(c, i, placed):
                    found = c
                    break
            if found is None:
                break
            placed.append(found)
        if len(placed) == len(halves):
            return [[x, 0, z] for x, z in placed]
    raise SceneError(f"Could not place {len(halves)} parts for spawn '{spawn['kind']}'; widen the region.")


def expand_scene(scene: dict, seed: int, robot: str, layout_of: Callable[[dict], dict]) -> dict:
    """The scene with `spawn` and `vary` replaced by plain settings for this seed.

    `layout_of(scene)` resets the backend with a scene and returns its public layout (part sizes
    and targets), which scattering needs; it is called only when the scene has `spawn`.
    """
    spawn, vary = scene.get("spawn"), scene.get("vary")
    config = {k: v for k, v in scene.items() if k not in ("spawn", "vary")}
    if not spawn and not vary:
        return config
    random = mulberry32(seed * 104729 + 7)
    for key, bounds in (vary or {}).items():
        if key not in VARIABLE_PHYSICS:
            raise SceneError(f"Task vary.{key} is not supported. Supported: {', '.join(VARIABLE_PHYSICS)}.")
        config[key] = _uniform(random, _range(bounds, f"vary.{key}"))
    if spawn:
        if spawn.get("kind") not in SPAWN_KINDS:
            raise SceneError(f"Unknown spawn kind '{spawn.get('kind')}'. Supported: {', '.join(SPAWN_KINDS)}.")
        layout = layout_of(config)
        halves = [part["grip_width_m"] / 2 for part in layout["parts"]]
        targets = [t["position"] for t in layout["targets"]]
        config["spawnPositions"] = place_parts(spawn, robot, halves, targets, random)
    return config
