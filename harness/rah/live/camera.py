"""Camera captures from the ARMATURE studio, with the privileged parts removed.

The studio's synthetic capture gives an RGB image, metric depth, a per-pixel instance ID and
full calibration. It also labels every instance and gives its true world pose. A program must
not see that: here instance IDs of task objects are replaced with anonymous IDs that are
shuffled per episode, and all labels and poses are dropped. What remains is what a camera plus
an ideal class-agnostic segmenter would give: which pixels belong together, not what they are.
"""

from __future__ import annotations

import array
import base64
import io
import json
import random
import struct
import zipfile
import zlib

ROBOT_ID = 1
SCENERY_ID = 2
FIRST_OBJECT_ID = 10


def anonymous_ids(object_ids: list[int], seed: int) -> dict[int, int]:
    """A per-episode mapping from the studio's instance IDs to anonymous ones."""
    shuffled = list(range(FIRST_OBJECT_ID, FIRST_OBJECT_ID + len(object_ids)))
    random.Random(f"rah-live-{seed}").shuffle(shuffled)
    return dict(zip(sorted(object_ids), shuffled))


def decode_capture(zip_bytes: bytes, seed: int) -> dict:
    """Turn a studio capture bundle into a view a program may see."""
    bundle = zipfile.ZipFile(io.BytesIO(zip_bytes))
    metadata = json.loads(bundle.read("metadata.json"))
    calibration = metadata["cameras"][0]
    labels = metadata["instances"]["labels"]
    objects = [label["id"] for label in labels if label.get("kind") == "task-object"]
    robot = {label["id"] for label in labels if label.get("kind") == "robot"}
    mapping = anonymous_ids(objects, seed)

    ids = array.array("I")
    ids.frombytes(bundle.read("instances.u32"))
    for i, value in enumerate(ids):
        if value in mapping:
            ids[i] = mapping[value]
        elif value in robot:
            ids[i] = ROBOT_ID
        elif value not in (0,):
            ids[i] = SCENERY_ID

    return {
        "camera": calibration["id"],
        "width": calibration["width"],
        "height": calibration["height"],
        "K": calibration["K"],
        "world_from_optical": calibration["worldFromOptical"],
        "step": metadata.get("simulationStep"),
        "stamp": metadata.get("timestamp"),
        "conventions": {
            "world": "+X right, +Y up (bench top at y = 0), metres",
            "optical": "+X right, +Y down, +Z forward; pixel centres at (u + 0.5, v + 0.5)",
            "depth": "optical-axis Z in metres; NaN where nothing was hit",
            "segments": "0 background, 1 robot, 2 scenery and fixtures, 10+ one ID per movable object "
                        "(anonymous, shuffled per episode; identify objects by appearance)",
        },
        "rgb_png": bundle.read("rgb.png"),
        "depth": bundle.read("depth.f32"),
        "segments": ids.tobytes(),
    }


def encode_view(view: dict) -> dict:
    """JSON-safe form of a view for the policy client."""
    out = {k: v for k, v in view.items() if k not in ("rgb_png", "depth", "segments")}
    for key in ("rgb_png", "depth", "segments"):
        out[key] = base64.b64encode(view[key]).decode("ascii")
    return out


def png_pixels(data: bytes) -> tuple[int, int, int, bytes]:
    """Decode an 8-bit, non-interlaced RGB or RGBA PNG: (width, height, channels, pixels)."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    offset, idat = 8, bytearray()
    width = height = colour = None
    while offset < len(data):
        (length,) = struct.unpack(">I", data[offset : offset + 4])
        kind = data[offset + 4 : offset + 8]
        chunk = data[offset + 8 : offset + 8 + length]
        offset += 12 + length
        if kind == b"IHDR":
            width, height, depth, colour, _, _, interlace = struct.unpack(">IIBBBBB", chunk)
            if depth != 8 or interlace or colour not in (2, 6):
                raise ValueError("only 8-bit non-interlaced RGB/RGBA PNGs are supported")
        elif kind == b"IDAT":
            idat += chunk
    channels = 3 if colour == 2 else 4
    raw = zlib.decompress(bytes(idat))
    stride = width * channels
    out = bytearray(stride * height)
    previous = bytearray(stride)
    p = 0
    for y in range(height):
        kind = raw[p]
        line = bytearray(raw[p + 1 : p + 1 + stride])
        p += 1 + stride
        if kind == 1:
            for x in range(channels, stride):
                line[x] = (line[x] + line[x - channels]) & 255
        elif kind == 2:
            for x in range(stride):
                line[x] = (line[x] + previous[x]) & 255
        elif kind == 3:
            for x in range(stride):
                left = line[x - channels] if x >= channels else 0
                line[x] = (line[x] + ((left + previous[x]) >> 1)) & 255
        elif kind == 4:
            for x in range(stride):
                a = line[x - channels] if x >= channels else 0
                b = previous[x]
                c = previous[x - channels] if x >= channels else 0
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                line[x] = (line[x] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 255
        out[y * stride : (y + 1) * stride] = line
        previous = line
    return width, height, channels, bytes(out)


NOISE_FIELDS = {
    "depth_sigma_m": "per-pixel depth noise at zero range (Gaussian standard deviation)",
    "depth_sigma_per_m2": "added depth noise per square metre of range, as stereo and ToF sensors grow",
    "depth_bias_m": "standard deviation of an offset shared by every pixel of one capture",
    "dropout": "fraction of pixels with no depth (NaN), at random",
    "edge_dropout": "chance that a pixel on a depth edge (a jump over 1 cm) has no depth",
    "segment_edge_px": "passes of boundary jitter: each pass may give a boundary pixel its neighbour's ID",
    "segment_miss": "fraction of object pixels the segmenter leaves as background (ID 0)",
}


def add_noise(view: dict, noise: dict, seed: int, capture: int) -> dict:
    """Degrade a clean capture the way a real RGB-D camera and segmenter would.

    Deterministic per episode seed and capture index, so a run reproduces exactly. RGB is left
    alone; depth gets range-dependent noise, a per-capture offset and holes (most of them on
    edges); segments get ragged boundaries and missed pixels.
    """
    unknown = set(noise) - set(NOISE_FIELDS)
    if unknown:
        raise ValueError(f"Unknown camera noise setting(s): {', '.join(sorted(unknown))}. "
                         f"Supported: {', '.join(NOISE_FIELDS)}")
    rng = random.Random(f"rah-noise-{seed}-{capture}")
    width, height = view["width"], view["height"]
    depth = array.array("f")
    depth.frombytes(view["depth"])
    ids = array.array("I")
    ids.frombytes(view["segments"])
    nan = float("nan")

    # Depth edges are found on the clean image, before noise blurs them.
    edge_p = noise.get("edge_dropout", 0.0)
    edges = []
    if edge_p:
        for v in range(height - 1):
            row = v * width
            for u in range(width - 1):
                i = row + u
                z = depth[i]
                for j in (i + 1, i + width):
                    w = depth[j]
                    if (z != z) != (w != w) or (z == z and w == w and abs(z - w) > 0.01):
                        edges.append(i if z == z and (w != w or z > w) else j)
                        break

    sigma0 = noise.get("depth_sigma_m", 0.0)
    sigma2 = noise.get("depth_sigma_per_m2", 0.0)
    bias = rng.gauss(0.0, noise["depth_bias_m"]) if noise.get("depth_bias_m") else 0.0
    dropout = noise.get("dropout", 0.0)
    gauss, uniform = rng.gauss, rng.random
    for i in range(len(depth)):
        z = depth[i]
        if z != z:
            continue
        if dropout and uniform() < dropout:
            depth[i] = nan
            continue
        sigma = sigma0 + sigma2 * z * z
        depth[i] = z + bias + (gauss(0.0, sigma) if sigma else 0.0)
    for i in edges:
        if uniform() < edge_p:
            depth[i] = nan

    for _ in range(int(noise.get("segment_edge_px", 0))):
        original = ids[:]
        for v in range(1, height - 1):
            row = v * width
            for u in range(1, width - 1):
                i = row + u
                own = original[i]
                for j in (i - 1, i + 1, i - width, i + width):
                    if original[j] != own:
                        if uniform() < 0.5:
                            ids[i] = original[j]
                        break
    miss = noise.get("segment_miss", 0.0)
    if miss:
        for i in range(len(ids)):
            if ids[i] >= FIRST_OBJECT_ID and uniform() < miss:
                ids[i] = 0

    return {**view, "depth": depth.tobytes(), "segments": ids.tobytes()}


def decode_backend_capture(raw: dict, seed: int) -> dict:
    """A view from a backend that renders its own cameras (the protocol's `capture` op).

    The backend labels object pixels 10 + i for object i, and robot and scenery as 1 and 2. Object
    IDs are shuffled here, per episode, exactly as for studio captures, so a program cannot read
    which part is which from the segment numbers.
    """
    mapping = anonymous_ids(list(raw.get("object_ids", [])), seed)
    ids = array.array("I")
    ids.frombytes(base64.b64decode(raw["segments"]))
    for i, value in enumerate(ids):
        if value >= FIRST_OBJECT_ID:
            ids[i] = mapping.get(value, SCENERY_ID)
    return {
        "camera": raw["camera"],
        "width": raw["width"],
        "height": raw["height"],
        "K": raw["K"],
        "world_from_optical": raw["world_from_optical"],
        "step": raw.get("step"),
        "stamp": raw.get("stamp"),
        "conventions": {
            "world": "+X right, +Y up (bench top at y = 0), metres",
            "optical": "+X right, +Y down, +Z forward; pixel centres at (u + 0.5, v + 0.5)",
            "depth": "optical-axis Z in metres; NaN where nothing was hit",
            "segments": "0 background, 1 robot, 2 scenery and fixtures, 10+ one ID per movable object "
                        "(anonymous, shuffled per episode; identify objects by appearance)",
        },
        "rgb_png": base64.b64decode(raw["rgb_png"]),
        "depth": base64.b64decode(raw["depth"]),
        "segments": ids.tobytes(),
    }
