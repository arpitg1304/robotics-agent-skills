"""The rig: the only surface an application sees.

A rig is a robot plus its peripherals behind a device bus. Applications discover
devices from their descriptors, read sensors, write actuator targets and advance
time. Evaluator state never crosses this interface.
"""

from __future__ import annotations

import json
from pathlib import Path

from .backend import PACKAGE_DIR, Backend, BackendError
from robot_env_protocol.scenes import SceneError, expand_scene


class EpisodeOver(Exception):
    """Raised when an application steps or commands a finished episode."""


def builtin(kind: str) -> list[str]:
    """Names of the rigs or tasks that ship with the package."""
    return sorted(p.stem for p in (PACKAGE_DIR / kind).glob("*.json"))


def resolve(kind: str, ref: str | Path) -> Path:
    """A path to a manifest file, or the name of a built-in one (`armature-panda-bench`)."""
    path = Path(ref)
    if path.is_file():
        return path
    shipped = PACKAGE_DIR / kind / (path.name if path.suffix == ".json" else f"{path.name}.json")
    if shipped.is_file():
        return shipped
    raise BackendError(f"No {kind[:-1]} file or built-in {kind[:-1]} named {str(ref)!r}. Built-in: {', '.join(builtin(kind))}")


def load_json(path: str | Path, required: tuple[str, ...]) -> dict:
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    missing = [key for key in required if key not in data]
    if missing:
        raise BackendError(f"{path}: missing required field(s): {', '.join(missing)}")
    return data


def load_rig(ref: str | Path) -> dict:
    return load_json(resolve("rigs", ref), ("name", "backend", "robot"))


def load_task(ref: str | Path) -> dict:
    path = resolve("tasks", ref)
    data = load_json(path, ("name",))
    if data.get("format") == "armature-project":
        # Keep user-provided names out of output paths and raw scene data off the device bus.
        seed = data.get("seed", 1)
        if type(seed) is not int:
            raise BackendError("Expected a numeric Studio project seed.")
        return {
            "name": "studio-placement",
            "instruction": "Place each indicated part in its zone, release and let it settle. Respect protected distractors.",
            "scene": {"studioProject": data},
            "seeds": {"dev": [seed]},
        }
    for field in ("instruction", "scene"):
        if field not in data:
            raise BackendError(f"{path}: missing required field(s): {field}")
    return data


class Rig:
    def __init__(self, backend: Backend, manifest: dict, *, inspector_cameras: bool = False):
        self._backend = backend
        self.manifest = manifest
        self.name = manifest["name"]
        #: Device descriptors keyed by device name, as reported by the backend.
        options = {"inspectorCameras": True} if inspector_cameras else {}
        configured = backend.request("configure", rig=manifest, **options)
        self.devices: dict[str, dict] = configured["devices"]
        #: Safety envelope the backend enforces; leaving it ends the episode.
        self.safety: dict | None = configured.get("safety")
        #: Public episode context: instruction, cell layout, step budget.
        self.task: dict = {}
        self._resolved_scene: dict | None = None
        self.done = True

    # -- episode lifecycle (used by the runner, not by applications) --

    def _begin(self, task: dict, seed: int) -> None:
        if "studioProject" in task["scene"] and "studioProject" not in self._backend.capabilities.get("scene", []):
            raise BackendError("Studio projects require the ARMATURE backend with placement-v1 support.")
        matched = task["scene"].get("matched", False)
        if matched and "matched" not in self._backend.capabilities.get("scene", []):
            raise BackendError("This backend does not support matched scenes. Update the adapter and simulator.")
        options = {}
        if matched:
            options["tracker"] = (self.manifest.get("peripherals") or {}).get("tracker")
        try:
            scene = expand_scene(task["scene"], seed, self.manifest["robot"],
                                 lambda base: self._backend.request("reset", scene=base, seed=seed)["layout"],
                                 **options)
        except SceneError as error:
            raise BackendError(str(error)) from None
        context = self._backend.request(
            "reset", scene=scene, goal=task.get("goal"), tolerance=task.get("tolerance"), seed=seed)
        self.task = {"name": task["name"], "instruction": task["instruction"], **context}
        self._resolved_scene = scene if matched else None
        self.done = False

    def _finish(self) -> dict:
        self.done = True
        result = self._backend.request("finish")
        if self._resolved_scene is not None:
            result["report"]["resolved_scene"] = self._resolved_scene
        return result

    # -- application interface --

    def read(self, device: str) -> dict:
        """Latest sample from a device. Check `stamp`: slow sensors return held samples."""
        return self._backend.request("read", device=device)

    def write(self, device: str, **command) -> None:
        """Set an actuator target. Takes effect on the next step and holds until replaced."""
        self._check()
        self._backend.request("write", device=device, command=command)

    def call(self, device: str, method: str, **params) -> dict:
        """Invoke a device service listed in its descriptor, such as the arm's `ik`."""
        return self._backend.request("call", device=device, method=method, params=params)

    def step(self, n: int = 1) -> dict:
        """Advance n control ticks. The simulator waits for you; slow code does not skew timing."""
        self._check()
        result = self._backend.request("step", n=n)
        self.done = result["done"]
        return result

    def mark(self, label: str) -> None:
        """Name the phase you are entering. Marks appear in the trace and failure reports."""
        self._backend.request("mark", label=label)

    def claim(self, kind: str, **fields) -> None:
        """State what you believe from your sensors, e.g. claim("object_position", id=0,
        position=[x, y, z]) in the world frame, or claim("holding", id=0). Claims are scored
        against ground truth in the report; nothing is returned here."""
        self._backend.request("claim", kind=kind, **fields)

    def _check(self) -> None:
        if self.done:
            raise EpisodeOver("Episode is over.")
