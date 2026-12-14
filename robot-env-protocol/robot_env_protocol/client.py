"""The protocol client: start a backend process and exchange JSON-lines requests with it."""

from __future__ import annotations

import json
import subprocess

PROTOCOL = 1


class BackendError(RuntimeError):
    """The backend rejected a request or is not usable."""


class Backend:
    """A running backend. One request per line out, one response per line back.

    `spec` is a rig's `backend` setting: `{"type": "armature"}`, `{"type": "mujoco"}`, or
    `{"type": "command", "argv": [...]}` for any executable that speaks the protocol.
    """

    def __init__(self, spec: dict):
        from .adapters import backend_command  # adapters import this module

        self._process = subprocess.Popen(
            backend_command(spec),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        self.info = self.request("hello")
        if self.info.get("protocol") != PROTOCOL:
            self.close()
            raise BackendError(f"Backend speaks protocol {self.info.get('protocol')}, expected {PROTOCOL}.")

    @property
    def capabilities(self) -> dict:
        """What the backend offers beyond the core; backends that do not say are browser-mirrored."""
        return self.info.get("capabilities") or {"mirror": True}

    def request(self, op: str, **fields) -> dict:
        scene = fields.get("scene") if op == "reset" else None
        if isinstance(scene, dict) and "matched" in scene:
            from .scenes import scene_digest

            if "matched" not in self.capabilities.get("scene", []):
                raise BackendError("Backend does not advertise matched scenes.")
            header = scene["matched"]
            if not isinstance(header, dict) or header.get("sha256") != scene_digest(scene):
                raise BackendError("Resolve the matched scene with expand_scene before reset (missing or stale digest).")
        process = self._process
        try:
            process.stdin.write(json.dumps({"op": op, **fields}) + "\n")
            process.stdin.flush()
            line = process.stdout.readline()
        except (BrokenPipeError, ValueError):
            line = ""
        if not line:
            stderr = process.stderr.read().strip() if process.poll() is not None else ""
            raise BackendError(f"Backend exited during '{op}'. {stderr[-2000:]}".strip())
        response = json.loads(line)
        if not response.get("ok"):
            raise BackendError(response.get("error", "unknown backend error"))
        return response.get("result", {})

    def close(self) -> None:
        process = self._process
        if process.poll() is None:
            process.stdin.close()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
        for stream in (process.stdout, process.stderr):
            stream.close()

    def __enter__(self) -> "Backend":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
