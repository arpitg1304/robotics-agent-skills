"""Client library for policies run with `rah live`.

A policy is a program of named steps. Each step perceives, acts or checks, and says what it
expected; the harness records the state around it. The same program runs in fast batches
(`rah run`, `rah verify`) and watched step by step (`rah live`), on rigs with cameras or with
a tracker.

    from rah import policy as p

    ctx = p.connect()
    with p.step("locate blocks") as s:
        view = p.look("overhead")
        blocks = p.objects(view)                      # one Segment per movable object, unlabelled
        ...
    p.finish()                                        # keep stepping until the episode ends

Everything here uses only the standard library. Perception helpers work on the arrays a camera
returns; motion primitives are executed by the harness, which owns IK, limits and safety.
"""

from __future__ import annotations

import array
import base64
import json
import math
import os
import sys
import urllib.request
from contextlib import contextmanager
from dataclasses import dataclass, field

from .live.camera import png_pixels


class EpisodeOver(Exception):
    """The episode ended (success, budget or safety). Stop acting; `finish()` exits cleanly."""


class PrimitiveError(Exception):
    """A primitive refused the call (bad arguments, no camera, ...)."""


class StepFailed(Exception):
    """Raised by `step(...).require(...)` when an expectation does not hold."""


_URL = os.environ.get("RAH_LIVE_URL")


def _call(op: str, **args):
    if not _URL:
        raise RuntimeError("Run this policy with `rah run policy.py --rig ... --task ...` (or `rah live`).")
    request = urllib.request.Request(
        _URL + "/api/policy", data=json.dumps({"op": op, "args": args}).encode(),
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(request, timeout=600) as response:
        reply = json.loads(response.read())
    if reply.get("ok"):
        return reply["result"]
    if reply.get("episode_over"):
        raise EpisodeOver(reply.get("error", "Episode is over."))
    raise PrimitiveError(reply.get("error", "unknown error"))


# --- context ---------------------------------------------------------------------------------


@dataclass
class Context:
    task: dict
    devices: dict
    safety: dict | None

    @property
    def layout(self) -> dict:
        return self.task["layout"]

    def part(self, name: str) -> dict:
        return next(p for p in self.layout["parts"] if p["name"] == name)

    def target(self, name: str) -> list[float]:
        return next(t["position"] for t in self.layout["targets"] if t["name"] == name)


def connect() -> Context:
    """Fetch the episode context: instruction, layout (goal, targets, parts with appearance),
    devices and safety envelope."""
    reply = _call("context")
    return Context(reply["task"], reply["devices"], reply.get("safety"))


def state() -> dict:
    """{step, stamp, done, tcp [x,y,z], joints, gripper, holding}."""
    return _call("state")


# --- steps -----------------------------------------------------------------------------------


class Step:
    def __init__(self, name: str):
        self.name = name
        self.result: dict = {}
        self.checks: dict = {}
        self.overlays: list = []

    def check(self, what: str, ok: bool, **numbers) -> bool:
        """Record an expectation and whether it held, with the numbers behind it."""
        self.checks[what] = {"ok": bool(ok), **numbers}
        return bool(ok)

    def require(self, what: str, ok: bool, **numbers) -> None:
        """Like check(), but a failure ends the step with StepFailed."""
        if not self.check(what, ok, **numbers):
            raise StepFailed(f"{self.name}: {what} did not hold {numbers or ''}".strip())

    def show_point(self, label: str, world_xyz, colour: str = "#ffcc00") -> None:
        """Draw a world point on the step's keyframes in the live page."""
        self.overlays.append({"type": "point", "label": label, "world": list(map(float, world_xyz)), "colour": colour})

    def show_box(self, label: str, box: "Box", colour: str = "#00e0ff") -> None:
        self.overlays.append({"type": "box", "label": label, "min": box.lower, "max": box.upper, "colour": colour})


@contextmanager
def step(name: str, **inputs):
    """A named step. Record results in `s.result`, expectations with `s.check` / `s.require`."""
    s = Step(name)
    _call("step_begin", name=name, inputs=_jsonable(inputs))
    try:
        yield s
    except EpisodeOver:
        raise
    except Exception as error:  # noqa: BLE001 - recorded, then re-raised to the policy
        status = "failed" if isinstance(error, StepFailed) else "error"
        try:
            _call("step_end", name=name, status=status, result=_jsonable(s.result), checks=s.checks,
                  overlays=s.overlays, error=f"{type(error).__name__}: {error}")
        except EpisodeOver:
            pass
        raise
    status = "ok" if all(c["ok"] for c in s.checks.values()) else "check_failed"
    _call("step_end", name=name, status=status, result=_jsonable(s.result), checks=s.checks, overlays=s.overlays)


def finish(max_seconds: float = 60) -> None:
    """Keep the simulation running until the episode ends, then exit the program.

    Success is judged with every goal relation holding, the gripper open and the parts at rest;
    the episode ends the moment that is true. Returning earlier counts as returning early.
    """
    try:
        _call("wait", seconds=max_seconds)
    except EpisodeOver:
        pass
    sys.exit(0)


def run(main) -> None:
    """Run `main(ctx)` and exit cleanly when the episode ends mid-policy."""
    try:
        main(connect())
    except EpisodeOver:
        sys.exit(0)
    finish()


# --- motion (executed by the harness) --------------------------------------------------------


def move_to(position, speed: float = 0.15, tolerance: float = 0.004, settle_s: float = 1.0) -> dict:
    """Straight-line tool move to [x, y, z] (world, metres) with a fixed top-down tool, then wait
    to converge. Returns {reached, error_m, converged, ik_residual_max_m, state}."""
    return _call("move_to", position=list(map(float, position)), speed=speed, tolerance=tolerance, settle_s=settle_s)


def gripper(position: float, max_s: float = 2.0) -> dict:
    """Command the jaw opening (device units) and wait until it stops moving."""
    return _call("gripper", position=float(position), max_s=max_s)


def close_until_contact(increment: float = 0.004, extra: float = 0.0, limit=None) -> dict:
    """Close in small steps until the jaw reports an object, then `extra` further.
    Returns {contact_at (None if nothing was caught), state}."""
    return _call("close_until_contact", increment=increment, extra=extra, limit=limit)


def wait(seconds: float) -> dict:
    return _call("wait", seconds=seconds)


def read(device: str) -> dict:
    """Latest sample from a device on the rig's bus, such as "tracker", "arm" or "gripper".
    Slow sensors return held samples: compare `stamp` to tell a fresh one."""
    return _call("read", device=device)


def mount_to_world(mount: dict, point) -> list[float]:
    """Transform a point from a mounted sensor's frame to the world, using the `mount` in the
    device's descriptor ({"xyz": [...], "rpy": [...]}, rotation applied Z-Y-X)."""
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a), math.sin(a)) for a in mount.get("rpy", [0, 0, 0]))
    rotation = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    origin = mount.get("xyz", [0, 0, 0])
    return [sum(rotation[i][j] * point[j] for j in range(3)) + origin[i] for i in range(3)]


def claim(kind: str, **fields) -> None:
    """State a belief to be scored against ground truth: claim("object_position", id=<part index>,
    position=[x, y, z]) or claim("holding", id=<part index or None>)."""
    _call("claim", kind=kind, **_jsonable(fields))


# --- perception ------------------------------------------------------------------------------


@dataclass
class View:
    """One RGB-D capture with class-agnostic segmentation and calibration."""

    camera: str
    width: int
    height: int
    K: list
    world_from_optical: list
    step: int
    depth: array.array  # float32, metres along the optical axis, NaN = no hit
    segments: array.array  # uint32: 0 background, 1 robot, 2 scenery, 10+ one per object
    rgb_png: bytes
    _rgb: bytes | None = field(default=None, repr=False)
    _channels: int = 3

    @property
    def rgb(self) -> bytes:
        if self._rgb is None:
            _, _, self._channels, self._rgb = png_pixels(self.rgb_png)
        return self._rgb

    def colour_at(self, index: int) -> tuple[int, int, int]:
        rgb, c = self.rgb, self._channels
        return rgb[index * c], rgb[index * c + 1], rgb[index * c + 2]

    def pixel_to_world(self, u: float, v: float, z: float) -> list[float]:
        """Back-project pixel (u, v) at optical depth z into the world frame."""
        fx, fy = self.K[0][0], self.K[1][1]
        cx, cy = self.K[0][2], self.K[1][2]
        x, y = (u + 0.5 - cx) * z / fx, (v + 0.5 - cy) * z / fy
        m = self.world_from_optical
        return [m[r][0] * x + m[r][1] * y + m[r][2] * z + m[r][3] for r in range(3)]

    def world_to_pixel(self, point) -> tuple[float, float] | None:
        """Project a world point into the image; None if behind the camera."""
        m = self.world_from_optical
        d = [point[i] - m[i][3] for i in range(3)]
        x, y, z = (sum(m[r][c] * d[r] for r in range(3)) for c in range(3))  # transpose of rotation
        if z <= 0:
            return None
        return self.K[0][0] * x / z + self.K[0][2] - 0.5, self.K[1][1] * y / z + self.K[1][2] - 0.5


def look(camera: str = "overhead") -> View:
    """Capture RGB, depth and segmentation from a camera on the rig."""
    raw = _call("look", camera=camera)
    depth = array.array("f")
    depth.frombytes(base64.b64decode(raw["depth"]))
    segments = array.array("I")
    segments.frombytes(base64.b64decode(raw["segments"]))
    return View(raw["camera"], raw["width"], raw["height"], raw["K"], raw["world_from_optical"], raw["step"],
                depth, segments, base64.b64decode(raw["rgb_png"]))


@dataclass
class Segment:
    """Pixels sharing one anonymous segment ID in one view."""

    id: int
    pixels: list[int]
    view: View

    @property
    def size(self) -> int:
        return len(self.pixels)

    def bbox(self) -> tuple[int, int, int, int]:
        us = [i % self.view.width for i in self.pixels]
        vs = [i // self.view.width for i in self.pixels]
        return min(us), min(vs), max(us), max(vs)

    def mean_colour(self) -> tuple[float, float, float]:
        total = [0, 0, 0]
        for i in self.pixels:
            for k, c in enumerate(self.view.colour_at(i)):
                total[k] += c
        n = max(1, len(self.pixels))
        return tuple(t / n for t in total)

    def eroded(self, radius: int = 1) -> "Segment":
        """Drop pixels within `radius` of the segment edge (where depth mixes surfaces)."""
        members = set(self.pixels)
        w, h = self.view.width, self.view.height
        keep = []
        for i in self.pixels:
            u, v = i % w, i // w
            if all(0 <= u + du < w and 0 <= v + dv < h and (v + dv) * w + u + du in members
                   for du in range(-radius, radius + 1) for dv in range(-radius, radius + 1)):
                keep.append(i)
        return Segment(self.id, keep, self.view)

    def top_points(self, band_m: float = 0.004) -> list[list[float]]:
        """World points within `band_m` of the segment's highest point: the top face, whose
        centre is robust to the sides a camera sees at an angle and to partial occlusion."""
        points = self.world_points()
        if not points:
            return []
        top = max(p[1] for p in points)
        return [p for p in points if p[1] >= top - band_m]

    def world_points(self) -> list[list[float]]:
        """Back-project every pixel with valid depth into the world frame."""
        w, out = self.view.width, []
        for i in self.pixels:
            z = self.view.depth[i]
            if z == z:  # not NaN
                out.append(self.view.pixel_to_world(i % w, i // w, z))
        return out


def segments(view: View) -> dict[int, Segment]:
    """All segments in a view, by ID (0 background, 1 robot, 2 scenery, 10+ objects)."""
    groups: dict[int, list[int]] = {}
    for i, sid in enumerate(view.segments):
        groups.setdefault(sid, []).append(i)
    return {sid: Segment(sid, pixels, view) for sid, pixels in groups.items()}


def objects(view: View, min_pixels: int = 20) -> list[Segment]:
    """Segments of movable objects only, largest first. Their IDs carry no meaning: identify
    objects by appearance (see match_colour) and position, and expect occlusion."""
    found = [s for sid, s in segments(view).items() if sid >= 10 and s.size >= min_pixels]
    return sorted(found, key=lambda s: -s.size)


def hex_to_rgb(colour: str) -> tuple[int, int, int]:
    colour = colour.lstrip("#")
    return tuple(int(colour[i : i + 2], 16) for i in (0, 2, 4))


def hue_saturation(rgb) -> tuple[float, float]:
    """Hue in degrees (0-360) and saturation (0-1) of an RGB colour."""
    r, g, b = (c / 255 for c in rgb)
    high, low = max(r, g, b), min(r, g, b)
    if high == low:
        return 0.0, 0.0
    d = high - low
    if high == r:
        hue = ((g - b) / d) % 6
    elif high == g:
        hue = (b - r) / d + 2
    else:
        hue = (r - g) / d + 4
    return hue * 60, d / high


def hue_difference(a, b) -> float:
    """Smallest angle between the hues of two RGB colours, in degrees."""
    d = abs(hue_saturation(a)[0] - hue_saturation(b)[0]) % 360
    return min(d, 360 - d)


def assign_by_colour(candidates: list[Segment], wanted: dict[str, str]) -> dict[str, tuple[Segment | None, float]]:
    """Assign segments to named objects by hue, one segment per object.

    `wanted` maps a name to a reference colour (hex). Rendered and real colours are lit and
    washed out, so raw RGB distance misleads; hue survives lighting much better. Each segment is
    used at most once (the assignment with the smallest total hue difference). Returns
    {name: (segment or None, hue difference in degrees)}; check the differences before trusting it.
    """
    from itertools import permutations

    names = list(wanted)
    colours = {s.id: s.mean_colour() for s in candidates}
    best, best_cost = None, float("inf")
    pool = candidates + [None] * max(0, len(names) - len(candidates))
    for chosen in permutations(pool, len(names)):
        cost = sum(180.0 if seg is None else hue_difference(colours[seg.id], hex_to_rgb(wanted[n]))
                   for n, seg in zip(names, chosen))
        if cost < best_cost:
            best, best_cost = chosen, cost
    return {n: (seg, 180.0 if seg is None else hue_difference(colours[seg.id], hex_to_rgb(wanted[n])))
            for n, seg in zip(names, best or [None] * len(names))}


@dataclass
class Box:
    """Axis-aligned box in the world frame."""

    lower: list[float]
    upper: list[float]

    @property
    def centre(self) -> list[float]:
        return [(a + b) / 2 for a, b in zip(self.lower, self.upper)]

    @property
    def size(self) -> list[float]:
        return [b - a for a, b in zip(self.lower, self.upper)]


def fit_box(points: list[list[float]], trim: float = 0.05) -> Box | None:
    """Axis-aligned box around world points, dropping the `trim` fraction of outliers per axis."""
    if not points:
        return None
    lower, upper = [], []
    for axis in range(3):
        values = sorted(p[axis] for p in points)
        k = int(len(values) * trim)
        values = values[k : len(values) - k] or values
        lower.append(values[0])
        upper.append(values[-1])
    return Box(lower, upper)


def centroid(points: list[list[float]]) -> list[float] | None:
    if not points:
        return None
    return [sum(p[i] for p in points) / len(points) for i in range(3)]


# --- geometric checks --------------------------------------------------------------------------


def horizontal_distance(a, b) -> float:
    """Distance in the bench plane (world x, z), ignoring height."""
    return math.hypot(a[0] - b[0], a[2] - b[2])


def near(a, b, tolerance: float) -> bool:
    return math.dist(a, b) <= tolerance


def _jsonable(value):
    return json.loads(json.dumps(value, default=lambda o: o.__dict__ if hasattr(o, "__dict__") else str(o)))
