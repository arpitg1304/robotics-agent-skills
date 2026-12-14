"""Scene generation from task files, done by the harness so every backend gets plain settings.

A task's `scene` may ask for layouts and physics that a simulator's own randomisation does not
give:

    spawn: {kind: "scatter" | "cluster", region: {<robot>: {x: [lo, hi], z: [lo, hi]}}, ...}
    vary:  {friction: [lo, hi], padFriction: [lo, hi], mass: [lo, hi]}

`expand_scene` turns them into `spawnPositions`, `friction`, `padFriction` and `mass`, drawn from
the episode seed. Backend jitter is separate unless the task opts into matched scenes. The random
generator is mulberry32, bit for bit as in JavaScript, so layouts match those the ARMATURE
bridge generated before this moved here.
"""

from __future__ import annotations

import hashlib
import json
import math
from copy import deepcopy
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


def expand_scene(scene: dict, seed: int, robot: str, layout_of: Callable[[dict], dict], *,
                 tracker: dict | None = None) -> dict:
    """The scene with `spawn` and `vary` replaced by plain settings for this seed.

    `layout_of(scene)` resets the backend with a scene and returns its public layout (part sizes
    and targets). Matched tasks instead use a shared bench and the configured rig tracker.
    """
    if "matched" in scene:
        scene = dict(scene)
        matched = scene.pop("matched")
        if matched is True:
            return _matched_scene(scene, seed, robot, tracker)
        if matched is not False:
            raise SceneError("Task scene.matched must be a boolean.")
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


# Metres in the protocol frame. Use one geometry definition for both adapters
# so a backend-specific layout query cannot influence the manifest.
# robot -> (cube side, row x, target x, spacing)
_BENCHES = {"panda": (0.04, 0.02, 0.23, 0.17), "so101": (0.04 * 0.65, 0.025, 0.065, 0.06)}


def scene_digest(config: dict) -> str:
    """Hash the resolved request without its own digest. This excludes post-settling state."""
    header = {k: v for k, v in config["matched"].items() if k != "sha256"}
    data = json.dumps({**config, "matched": header}, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def _matched_scene(scene, seed, robot, tracker):
    allowed = {"task", "object", "objectCount", "maxSteps", "randomize", "spawn", "vary",
               "spawnPositions", "goalPositions", "objectMasses", *VARIABLE_PHYSICS}
    if unsupported := scene.keys() - allowed:
        raise SceneError(f"Unsupported matched settings: {sorted(unsupported)}.")
    task, count = scene.get("task", "transfer"), scene.get("objectCount", 3)
    if robot not in _BENCHES or task not in ("stack", "transfer") or scene.get("object", "blocks") != "blocks":
        raise SceneError("Matched scenes support Panda or SO-101 with stack or transfer blocks.")
    if type(count) is not int or count < 1 or type(seed) is not int or abs(seed) > 2**53 - 1:
        raise SceneError("Matched scenes require a positive objectCount and a safe integer seed.")
    if "spawn" in scene and "spawnPositions" in scene:
        raise SceneError("Choose spawn or spawnPositions, not both.")
    side, origin, target, spacing = _BENCHES[robot]
    height = side / 2 + 0.001
    jitter = scene.get("randomize", False)
    if type(jitter) is not bool:
        raise SceneError("Matched randomize must be a boolean.")

    def finite(v):
        return type(v) in (int, float) and math.isfinite(v)

    def vectors(key, default):
        values = scene.get(key, default)
        if not (isinstance(values, list) and len(values) == count and
                all(isinstance(p, list) and len(p) == 3 and all(map(finite, p)) for p in values)):
            raise SceneError(f"{key} needs {count} finite xyz vectors.")
        return [p.copy() for p in values]

    goals = vectors("goalPositions", [
        [target, height + side * i, 0] if task == "stack" else [target, height, spacing * (i - 1)]
        for i in range(count)
    ])
    # Resolve scatter and vary using the existing generator and a fixed draw order.
    layout = {"parts": [{"grip_width_m": side}] * count, "targets": [{"position": g} for g in goals]}
    vary = scene.get("vary") or {}
    if not isinstance(vary, dict):
        raise SceneError("Matched vary must be an object.")
    config = expand_scene({**scene, "vary": dict(sorted(vary.items()))}, seed, robot, lambda _: layout)
    config = {"task": task, "object": "blocks", "objectCount": count, "maxSteps": 1800,
              "mass": 0.06, "friction": 0.8, "padFriction": 2.8, **config, "randomize": False}
    if any(not finite(config[k]) or config[k] < 0 for k in VARIABLE_PHYSICS) or not config["mass"]:
        raise SceneError("Matched friction must be nonnegative and mass positive.")
    if type(config["maxSteps"]) is not int or config["maxSteps"] < 1:
        raise SceneError("Matched maxSteps must be a positive integer.")
    # Independent streams keep part masses unchanged when a layout is edited.
    meta = {"version": 1, "robot": robot, "seed": seed, "tracker": deepcopy(tracker),
            "trackerSeed": (seed * 7919 + 17) & MASK, "massSeed": (seed * 7919 + 3) & MASK,
            "layoutSeed": seed & MASK, "variationSeed": (seed * 104729 + 7) & MASK}
    random = mulberry32(meta["layoutSeed"])
    if "spawnPositions" not in config:
        config["spawnPositions"] = [
            [origin + ((random() - 0.5) * 0.055 if jitter else 0), height,
             spacing * (i - 1) + ((random() - 0.5) * 0.035 if jitter else 0)] for i in range(count)
        ]
    positions = vectors("spawnPositions", config["spawnPositions"])
    config["spawnPositions"] = [[x, height, z] for x, _, z in positions]
    config["goalPositions"] = goals
    random = mulberry32(meta["massSeed"])
    masses = config.get("objectMasses", [config["mass"] * (0.75 + 0.5 * random() if jitter else 1) for _ in goals])
    if not (isinstance(masses, list) and len(masses) == count and all(finite(m) and m > 0 for m in masses)):
        raise SceneError(f"objectMasses needs {count} positive masses in kg.")
    config["objectMasses"] = masses.copy()
    config["matched"] = meta
    meta["sha256"] = scene_digest(config)
    return config
