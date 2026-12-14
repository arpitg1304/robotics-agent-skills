"""Run Studio's one-shot authoring adapter outside the policy/device channel."""

from __future__ import annotations

import json
import math
import shutil
import subprocess
from pathlib import Path

from ...client import BackendError
from .. import resolve_armature_home


def author(request: dict, *, home: str | None = None, timeout: float = 120) -> tuple[int, dict]:
    """Return Studio's exit status and JSON response, including negative outcomes.

    Keep engine-specific validation and hashing in the same build used by Studio.
    An explicit checkout must never silently select another simulator version.
    """
    if not isinstance(request, dict) or not isinstance(request.get("op"), str):
        raise ValueError("Expected a JSON object with an op string.")
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("The wall-clock timeout must be finite and positive.")
    data = json.dumps(request, ensure_ascii=False, allow_nan=False).encode()
    root = Path(home).expanduser().resolve() if home else resolve_armature_home()
    entry = root / "dist" / "armature-experiment.mjs"
    if not entry.is_file():
        raise BackendError(f"Missing {entry}. Run npm ci and npm run build in a compatible ARMATURE checkout.")
    node = shutil.which("node")
    if not node:
        raise BackendError("ARMATURE authoring needs Node.js 22+ on PATH.")
    # subprocess.run kills and reaps the child on timeout or interruption.
    try:
        proc = subprocess.run([node, str(entry)], input=data, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise TimeoutError(f"Studio exceeded {timeout:g} seconds.") from exc
    if proc.returncode not in (0, 1, 2):
        raise BackendError(f"Studio stopped unexpectedly (process status {proc.returncode}).")
    try:
        response = json.loads(proc.stdout)
    except (UnicodeError, ValueError) as exc:
        detail = proc.stderr.decode(errors="replace").strip()[:500]
        raise BackendError(f"Invalid Studio response. {detail}".strip()) from exc
    if not isinstance(response, dict) or response.get("ok") is not (proc.returncode == 0):
        raise BackendError("Studio returned an inconsistent response and exit status.")
    return proc.returncode, response
