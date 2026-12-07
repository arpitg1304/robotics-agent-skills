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
