"""Run policy programs against a rig: watched live, or in fast batches.

Up to three processes take part:

- the backend bridge (Node or Python), the authoritative simulator and evaluator;
- the policy, a separate program that calls the primitives below over HTTP (see `rah.policy`);
- a browser with the ARMATURE studio, only when something needs to be seen: a person watching
  (`rah live`), or a rig with cameras, whose images the studio renders. It displays full native MuJoCo states
  or advances ARMATURE in step with its deterministic backend.

The harness owns the motion primitives, safety and the evaluator, and records every step the
policy declares (inputs, results, checks, state, and keyframes when asked).
"""

from __future__ import annotations

import base64
import json
import math
import os
import queue
import secrets
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import robot_env_protocol

from ..backend import PACKAGE_DIR, Backend, BackendError, resolve_armature_home
from ..rig import EpisodeOver, Rig
from ..runner import SEALED_DIR, app_digest, blind_report, blind_summary, blind_trace_row, mark_early_return
from .camera import add_noise, decode_backend_capture, decode_capture, encode_view

# ARMATURE's own placement tolerance; the studio ends its episode when every part is inside it.
STUDIO_AT_TOLERANCE_M = 0.018

VIEWER = PACKAGE_DIR / "viewer" / "live.html"
BROWSER = Path(__file__).resolve().parent / "browser.mjs"
STUDIO_BUILD = Path("dist") / "robotics-arm-studio.html"

# Appearance of task objects in the ARMATURE studio, by object index: public, like a cell drawing.
OBJECT_COLOURS = [("terracotta", "#db7757"), ("blue", "#76b7e6"), ("green", "#b5d47a")]


class PolicyError(Exception):
    """A primitive was called wrongly; reported to the policy, the episode continues."""


# --- browser channel -------------------------------------------------------------------------


class BrowserChannel:
    """Commands to the studio page, which long-polls for them and posts results back."""

    def __init__(self):
        self._commands: dict[int, dict] = {}
        self._available = threading.Condition()
        self._generation = 0
        self._sent: set[int] = set()
        self._resume: dict | None = None
        self._results: dict[int, queue.Queue] = {}
        self._next_id = 0
        self.connected = threading.Event()

    def request(self, op: str, timeout: float = 120, **fields):
        with self._available:
            self._next_id += 1
            command_id = self._next_id
            box: queue.Queue = queue.Queue(maxsize=1)
            self._results[command_id] = box
            self._commands[command_id] = {"id": command_id, "op": op, **fields}
            self._available.notify_all()
        try:
            response = box.get(timeout=timeout)
        except queue.Empty:
            raise BackendError(f"The studio page did not answer '{op}' within {timeout:g} s. Is it open?") from None
        finally:
            with self._available:
                self._results.pop(command_id, None)
                self._commands.pop(command_id, None)
                self._sent.discard(command_id)
        if not response.get("ok"):
            raise BackendError(f"Studio: {response.get('error', 'unknown error')}")
        return response.get("result")

    def next_command(self, timeout: float, reconnect: bool = False):
        self.connected.set()
        with self._available:
            if reconnect:
                self._generation += 1
                self._available.notify_all()
                # Only snapshots and startup are idempotent. Never repeat an action batch.
                for key, command in self._commands.items():
                    if command["op"] in ("native", "ready"):
                        self._sent.discard(key)
                if self._resume is not None:
                    return self._resume
            generation = self._generation
            self._available.wait_for(lambda: self._commands.keys() - self._sent or self._generation != generation,
                                     timeout)
            if self._generation != generation or not self._commands.keys() - self._sent:
                return None
            key = min(self._commands.keys() - self._sent)
            self._sent.add(key)
            return self._commands[key]

    def deliver(self, response: dict) -> None:
        with self._available:
            key = response.get("id")
            box = self._results.pop(key, None)
            if box is None:
                return
            command = self._commands.pop(key)
            self._sent.discard(key)
            if command["op"] == "native" and response.get("ok"):
                self._resume = {"op": "native", "stream": command["stream"],
                                "states": command["states"][-1:], "speed": 0, "resume": True}
            box.put_nowait(response)


# --- session -----------------------------------------------------------------------------------


class LiveSession:
    def __init__(self, manifest: dict, task: dict, out_dir: Path, *, headless: bool, speed: float,
                 step_mode: bool, keyframes: bool | None = None, record: Path | None = None, frames: int = 0):
        self.manifest = manifest
        self.task = task
        self.out_dir = out_dir
        self.headless = headless
        self.speed = speed
        self.record = record
        self.frame_every = frames  # save a JPEG of the scene every N control ticks (0 = off)
        self.watched = not headless or record is not None  # someone, or a recording, is looking
        # Keyframes cost a camera capture before and after every step: on when watched, off in
        # batch runs unless asked for.
        self.keyframes = self.watched if keyframes is None else keyframes
        self.blind = False  # set by run_policy: report only what a real cell would
        self.channel = BrowserChannel()
        self.events: list[dict] = []
        self._events_lock = threading.Lock()
        self._lock = threading.RLock()  # one primitive at a time
        self.control = {"paused": step_mode, "advance": threading.Event()}
        self.rig: Rig | None = None
        self.backend: Backend | None = None
        self.episode: dict | None = None
        self._pending_ticks: list = []
        self.inspection = False
        self._snapshots: list[dict] = []
        self._marks: list[dict] = []
        self.state_frames = False
        self._stream = 0
        self.browser_key = secrets.token_urlsafe(24)
        cameras = manifest.get("peripherals", {}).get("cameras")
        self.camera_spec = cameras or None
        self.calibration = {}
        # Whether the browser studio is needed is decided in start(), once the backend has said what
        # it can do: it is needed to show the run, to record frames, or to render camera images
        # for a backend that has no `capture` of its own.
        self.use_browser = self.watched or frames > 0
        self.backend_captures = False
        self.server = None
        self.browser = None

    # -- events for the page --

    def emit(self, kind: str, **fields) -> None:
        with self._events_lock:
            self.events.append({"seq": len(self.events), "type": kind, "time": time.time(), **fields})

    def events_since(self, since: int) -> list[dict]:
        with self._events_lock:
            return self.events[since:]

    # -- lifecycle --

    def start(self) -> str:
        self.studio = None
        self.backend = Backend(self.manifest["backend"])
        # Older backends do not declare capabilities; they are browser-mirrored, like ARMATURE.
        capabilities = self.backend.capabilities
        self.backend_captures = bool(capabilities.get("capture"))
        self.use_browser = self.watched or self.frame_every > 0 or (self.camera_spec is not None and not self.backend_captures)
        self.state_frames = (self.use_browser or self.inspection) and capabilities.get("stateFrames") == 1
        if self.inspection and (not self.state_frames or self.backend.info.get("backend") != "mujoco"):
            raise BackendError("--inspect requires the native MuJoCo backend with stateFrames v1.")
        if self.use_browser and not (self.state_frames or capabilities.get("mirror")):
            raise BackendError(
                f"The {self.backend.info.get('backend')} backend cannot be watched or recorded in the browser studio "
                "yet; run it in batch (`rah run`, `rah verify`) without --frames.")
        if self.use_browser:
            at_m = (self.task.get("tolerance") or {}).get("at_m")
            if not self.state_frames and at_m is not None and at_m < STUDIO_AT_TOLERANCE_M:
                # The studio mirror ends its episode by ARMATURE's built-in rule (every part within
                # 18 mm of its target, gripper open). With a tighter task tolerance it would stop
                # rendering while the episode is still running, so refuse up front.
                raise BackendError(
                    f"Task '{self.task['name']}' sets tolerance.at_m = {at_m}, tighter than the "
                    f"{STUDIO_AT_TOLERANCE_M * 1000:.0f} mm at which the ARMATURE studio ends an "
                    "episode by itself. Camera rigs and watched runs mirror the studio, so they "
                    "cannot run it; use a bench rig, or a tolerance of at least 18 mm.")
            home = resolve_armature_home(None if self.state_frames else self.manifest["backend"].get("home"))
            self.studio = home / STUDIO_BUILD
            if not self.studio.is_file():
                raise BackendError(
                    f"{self.studio} not found. Run `rah setup armature` (it builds the studio page), which "
                    "watching a run and rigs with cameras need.")
        self.rig = Rig(self.backend, self.manifest, inspector_cameras=self.inspection)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), _handler(self))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        url = f"http://127.0.0.1:{self.server.server_address[1]}/"
        if not self.use_browser:
            return url
        node = shutil.which("node")
        # Sensor-only runs do not need post-processing on the spectator viewport.
        view = "" if self.watched or self.frame_every else "?sensors"
        self.browser = subprocess.Popen(
            [node, str(BROWSER), url + view + "#" + self.browser_key, str(home), "headless" if self.headless else "headed",
             *([str(self.record)] if self.record else [])],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
        )
        if not self.channel.connected.wait(90):
            raise BackendError("The studio page did not connect. " + _tail(self.browser))
        self.channel.request("ready", timeout=120)
        if self.camera_spec and not self.backend_captures:
            self.channel.request("cameras", width=self.camera_spec.get("width", 640),
                                 height=self.camera_spec.get("height", 480))
        self.emit("session", rig=self.manifest["name"], task=self.task["name"],
                  instruction=self.task["instruction"], url=url,
                  devices=self.devices(), headless=self.headless)
        return url

    def close(self) -> None:
        closers = [self.backend.close] if self.backend is not None else []
        if self.server is not None:
            closers = [self.server.shutdown, self.server.server_close, *closers]
        if self.browser is not None:
            closers = [lambda: self.browser.stdin.close(), lambda: self.browser.wait(10), *closers]
        for closer in closers:
            try:
                closer()
            except Exception:  # noqa: BLE001 - best effort shutdown
                pass
        if self.browser is not None:
            if self.browser.poll() is None:
                self.browser.kill()
                self.browser.wait()
            if self.browser.stderr:
                self.browser.stderr.close()

    def _bind_cameras(self, config: dict) -> None:
        """Use only calibrated devices allowed by both the project and the rig."""
        self.calibration = {}
        spec = self.manifest.get("peripherals", {}).get("cameras")
        self.camera_spec = spec or None
        if not spec or "cameras" not in config:
            return
        allowed = spec.get("names", ["overhead", "wrist"])
        self.calibration = {c["id"]: c for c in config["cameras"]["cameras"]
                            if c["enabled"] and c["id"] in allowed}
        if not self.calibration:
            raise BackendError("No enabled project camera matches this rig. Check camera IDs and mounts.")
        self.camera_spec = {**spec, "names": list(self.calibration)}

    def devices(self) -> dict:
        devices = dict(self.rig.devices)
        if self.camera_spec:
            for name in self.camera_spec.get("names", ["overhead", "wrist"]):
                devices[name] = {
                    "kind": "sensor", "type": "rgbd_camera",
                    "read": "look(camera) -> rgb, depth (m), segments (anonymous per-object IDs), K, world_from_optical",
                    "resolution": [self.camera_spec.get("width", 640), self.camera_spec.get("height", 480)],
                    "note": "Ideal pinhole RGB-D with class-agnostic segmentation: no labels, no object poses.",
                }
                if name in self.calibration:
                    c = self.calibration[name]
                    devices[name].update(
                        resolution=[c["width"], c["height"]], mount=c["mount"],
                        position_m=c["position"], rotation_xyz_deg=c["rotation"],
                        vertical_fov_deg=c["fov"], clip_m=[c["near"], c["far"]],
                        exposure_ev=c["exposureEV"],
                    )
                noise = self.camera_spec.get("noise")
                if noise:
                    devices[name]["note"] = ("Pinhole RGB-D with class-agnostic segmentation (no labels, no object "
                                             "poses), degraded like a real sensor: depth noise growing with range, an "
                                             "offset per capture, holes on edges, ragged segments and missed pixels. "
                                             "Different on every look.")
                    devices[name]["noise"] = dict(noise)
        return devices

    # -- episodes --

    def run_episode(self, seed: int, command: list[str], cwd: Path, timeout_s: float) -> dict:
        directory = self.out_dir / f"episode-{seed}"
        directory.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self.rig._begin(self.task, seed)
            self._pending_ticks.clear()
            if self.state_frames:
                self._stream += 1
                initial = self.backend.request("frame")
                if self.inspection:
                    self._snapshots = [initial]
                    self._marks = []
                    self._camera_samples = []
                    self._camera_bytes = self._omitted_samples = 0
                if self.use_browser:
                    self.channel.request("native", stream=self._stream, states=[initial], speed=0)
            elif self.use_browser:
                mirror = self.backend.request("mirror")
                self._bind_cameras(mirror["config"])
                reply = self.channel.request("reset", robot=mirror["robot"], config=mirror["config"])
                if self.calibration and reply.get("cameras") != mirror["config"]["cameras"]:
                    raise BackendError("Studio did not apply the project calibration. Rebuild ARMATURE.")
            context = self._public_context()
            self.episode = {"seed": seed, "dir": directory, "steps": [], "open": {}, "context": context,
                            "views": 0, "log": []}
        self.emit("episode_start", seed=seed, context=context)
        # The policy imports `rah.policy`; make the package importable when rah runs from a checkout.
        path = os.pathsep.join(filter(None, [str(PACKAGE_DIR.parent), str(Path(robot_env_protocol.__file__).parent.parent),
                                             os.environ.get("PYTHONPATH")]))
        env = {**os.environ, "RAH_LIVE_URL": self._url(), "RAH_SEED": str(seed), "PYTHONUNBUFFERED": "1",
               "PYTHONPATH": path}
        started = time.monotonic()
        process = subprocess.Popen(command, cwd=cwd, env=env, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
        reader = threading.Thread(target=self._read_output, args=(process,), daemon=True)
        reader.start()
        app_error = None
        try:
            process.wait(timeout=timeout_s if timeout_s > 0 else None)
        except subprocess.TimeoutExpired:
            process.kill()
            app_error = f"Timed out after {timeout_s:g}s of wall-clock time."
        reader.join(5)
        process.stdout.close()
        if process.returncode not in (0, None) and app_error is None:
            tail = "".join(line + "\n" for line in self.episode["log"][-15:])
            app_error = f"Policy exited with code {process.returncode}.\n{tail}"
        with self._lock:
            self._flush()
            result = self.rig._finish()
            report = result["report"]
            report["seed"] = seed
            report["wall_seconds"] = round(time.monotonic() - started, 3)
            if app_error and not report["success"]:
                report["app_error"] = app_error
                report["outcome"] = "app_error"
            elif not app_error:
                mark_early_return(report)
            report["policy_steps"] = [_summary(step) for step in self.episode["steps"]]
            first = next((s for s in self.episode["steps"] if s["status"] != "ok"), None)
            report["first_failed_step"] = first["name"] if first else None
            report["timing"] = self.episode.get("timing", {})
            if self.inspection:
                from .inspector import build_inspection
                from .inspection_io import save_inspection
                record = build_inspection(self._snapshots, report, seed=seed, marks=self._marks)
                record.update(rig=self.manifest["name"], task=self.task["name"], backendVersion=self.backend.info["version"])
                record.update(captures=self._camera_samples, omittedCaptures=self._omitted_samples,
                              policyDigest=app_digest(Path(command[1])))
                save_inspection(self.out_dir, seed, record)
                self._camera_samples.clear()
                self._snapshots.clear()
            self._write_episode(directory, result)
            self.episode = None
        public = blind_report(report) if self.blind else _public_report(report)
        self.emit("episode_end", seed=seed, report=public)
        return {"report": report, "trace": result["trace"], "replay": result.get("replay")}

    def _public_context(self) -> dict:
        context = json.loads(json.dumps(self.rig.task))
        for i, part in enumerate(context.get("layout", {}).get("parts", [])):
            name, colour = OBJECT_COLOURS[i % len(OBJECT_COLOURS)]
            part.setdefault("appearance", {"colour": name, "rgb_hex": colour})
            if self.camera_spec:
                part.pop("tracker_id", None)
        return context

    def _read_output(self, process) -> None:
        for line in process.stdout:
            line = line.rstrip("\n")
            self.episode["log"].append(line) if self.episode else None
            self.emit("log", text=line)

    def _url(self) -> str:
        return f"http://127.0.0.1:{self.server.server_address[1]}"

    def _write_episode(self, directory: Path, result: dict) -> None:
        with (directory / "steps.jsonl").open("w", encoding="utf-8") as handle:
            for step in self.episode["steps"]:
                handle.write(json.dumps(step) + "\n")
        (directory / "policy.log").write_text("\n".join(self.episode["log"]) + "\n", encoding="utf-8")

    # -- control from the page --

    def set_control(self, action: str, value=None) -> dict:
        if action == "pause":
            self.control["paused"] = True
        elif action == "run":
            self.control["paused"] = False
            self.control["advance"].set()
        elif action == "step":
            self.control["paused"] = True
            self.control["advance"].set()
        elif action == "speed":
            self.speed = float(value)
        self.emit("control", paused=self.control["paused"], speed=self.speed)
        return {"paused": self.control["paused"], "speed": self.speed}

    def _gate(self) -> None:
        """Hold the policy at a step boundary while paused; one step per 'step' press."""
        if not self.control["paused"]:
            return
        self.emit("waiting")
        self.control["advance"].wait()
        self.control["advance"].clear()

    def _browser(self, op: str, **fields):
        """A browser request, with its wall time added to the episode's timing."""
        started = time.monotonic()
        try:
            return self.channel.request(op, **fields)
        finally:
            if self.episode is not None:
                timing = self.episode.setdefault("timing", {})
                timing[op] = round(timing.get(op, 0.0) + time.monotonic() - started, 4)
                timing[op + "_calls"] = timing.get(op + "_calls", 0) + 1

    # -- simulation --

    def _advance(self, n: int = 1) -> dict:
        options = {"frames": True} if self.state_frames else {"actions": self.use_browser}
        limit = 6 if self.watched else (30 if self.state_frames else 100000)
        while True:
            # A single long policy step must also respect the snapshot batch bound.
            count = min(n, limit - len(self._pending_ticks)) if self.state_frames else n
            result = self.backend.request("step", n=count, **options)
            self.rig.done = result["done"]
            if self.inspection:
                self._snapshots.extend(result["frames"])
            n -= count
            if not self.use_browser:
                if n > 0 and not self.rig.done:
                    continue
                return result
            self._pending_ticks.extend(result["frames"] if self.state_frames else result.get("actions", []))
            if len(self._pending_ticks) >= limit or result["done"]:
                self._flush()
            if n <= 0 or result["done"]:
                return result

    def _sync(self) -> None:
        """Bring the watched studio up to date at the end of a primitive."""
        if self.watched:
            self._flush()

    def _flush(self) -> None:
        if self._pending_ticks:
            ticks, self._pending_ticks = self._pending_ticks, []
            fields = {"stream": self._stream, "states": ticks} if self.state_frames else {"actions": ticks}
            result = self._browser("native" if self.state_frames else "play", **fields,
                                   speed=self.speed, timeout=600, frame_every=self.frame_every)
            if self.episode is not None:
                self.episode.setdefault("timing", {})["mirrored_ticks"] = (
                    self.episode.get("timing", {}).get("mirrored_ticks", 0) + len(ticks))
                for frame in (result or {}).get("frames", []):
                    path = self.episode["dir"] / "frames" / f"{frame['tick']:06d}.jpg"
                    path.parent.mkdir(exist_ok=True)
                    path.write_bytes(base64.b64decode(frame["jpeg"]))

    def _need_episode(self) -> None:
        if self.episode is None:
            raise PolicyError("No episode is running.")
        if self.rig.done:
            raise EpisodeOver("Episode is over.")

    def _state(self) -> dict:
        arm, gripper = self.rig.read("arm"), self.rig.read("gripper")
        return {"step": round(arm["stamp"] * self.rig.task["control_hz"]), "stamp": arm["stamp"],
                "done": self.rig.done, "tcp": arm["tcp"], "joints": arm["position"],
                "gripper": gripper["position"], "holding": gripper["object_detected"]}

    # -- primitives (called by the policy) --

    def call(self, op: str, args: dict):
        with self._lock:
            if op == "context":
                if self.episode is None:
                    raise PolicyError("No episode is running.")
                return {"task": self.episode["context"], "devices": self.devices(),
                        "safety": self.rig.safety}
            if op == "state":
                if self.episode is None:
                    raise PolicyError("No episode is running.")
                return self._state()
            handler = getattr(self, f"op_{op}", None)
            if handler is None:
                raise PolicyError(f"Unknown primitive '{op}'.")
            self._need_episode()
            return handler(**args)

    def op_step(self, n: int = 1) -> dict:
        self._advance(int(n))
        return self._state()

    def op_wait(self, seconds: float) -> dict:
        ticks = max(1, round(seconds * self.rig.task["control_hz"]))
        for _ in range(ticks):
            if self.rig.done:
                break
            self._advance()
        return self._state()

    def op_move_to(self, position, speed: float = 0.15, tolerance: float = 0.004, settle_s: float = 1.0) -> dict:
        """Straight line in Cartesian space to `position`, then wait to converge."""
        target = [float(v) for v in position]
        if len(target) != 3 or not all(map(math.isfinite, target)):
            raise PolicyError("move_to needs a finite [x, y, z] in metres.")
        hz = self.rig.task["control_hz"]
        start = self.rig.read("arm")["tcp"]
        distance = math.dist(start, target)
        ticks = max(1, round(distance / max(1e-3, float(speed)) * hz))
        worst_residual = 0.0
        q = self.rig.read("arm")["position"]
        for i in range(1, ticks + 1):
            s = i / ticks
            s = s * s * (3 - 2 * s)
            waypoint = [a + (b - a) * s for a, b in zip(start, target)]
            solution = self.rig.call("arm", "ik", position=waypoint, seed=q)
            q = solution["position"]
            worst_residual = max(worst_residual, solution["residual"])
            self.rig.write("arm", position=q)
            self._advance()
            if self.rig.done:
                break
        for _ in range(round(settle_s * hz)):
            if self.rig.done or math.dist(self.rig.read("arm")["tcp"], target) < tolerance:
                break
            self._advance()
        self._sync()
        reached = self.rig.read("arm")["tcp"]
        error = math.dist(reached, target)
        return {"reached": reached, "error_m": error, "converged": error < tolerance,
                "ik_residual_max_m": worst_residual, "state": self._state()}

    def op_gripper(self, position: float, max_s: float = 2.0) -> dict:
        """Command an opening and wait until the jaw stops moving."""
        self.rig.write("gripper", position=float(position))
        hz, last, still = self.rig.task["control_hz"], None, 0
        for _ in range(round(max_s * hz)):
            if self.rig.done:
                break
            self._advance()
            current = self.rig.read("gripper")["position"]
            still = still + 1 if last is not None and abs(current - last) < 1e-5 else 0
            last = current
            if still >= 3:
                break
        self._sync()
        return self._state()

    def op_close_until_contact(self, increment: float = 0.004, extra: float = 0.0, limit=None) -> dict:
        """Close in small increments until the jaw reports an object, then close `extra` further."""
        spec = self.rig.devices["gripper"]
        closed = spec["closed"] if limit is None else float(limit)
        direction = -1 if closed < spec["open"] else 1
        position = self.rig.read("gripper")["position"]
        contact = None
        while (closed - position) * direction > 0 and not self.rig.done:
            position = position + direction * abs(increment)
            self.rig.write("gripper", position=position)
            self._advance(2)
            if self.rig.read("gripper")["object_detected"]:
                contact = self.rig.read("gripper")["position"]
                break
        if contact is None and not self.rig.done:
            # A large increment outruns the velocity-limited jaw: the command is at the limit
            # while the jaw is still closing. Wait until it touches something or stops, so
            # "nothing caught" is only reported once the jaw has finished moving.
            last, still = None, 0
            for _ in range(round(2.0 * self.rig.task["control_hz"])):
                self._advance()
                sample = self.rig.read("gripper")
                if sample["object_detected"]:
                    contact = sample["position"]
                    self.rig.write("gripper", position=contact)  # hold at contact, not at the limit
                    break
                still = still + 1 if last is not None and abs(sample["position"] - last) < 1e-5 else 0
                last = sample["position"]
                if still >= 3 or self.rig.done:
                    break
        if contact is not None and extra:
            self.rig.write("gripper", position=contact + direction * abs(extra))
            self._advance(4)
        self._sync()
        return {"contact_at": contact, "state": self._state()}

    def op_look(self, camera: str = "overhead") -> dict:
        if not self.camera_spec:
            raise PolicyError("This rig has no cameras. Use a camera rig (rah list).")
        self._flush()
        view = self._capture(camera)
        noise = self.camera_spec.get("noise")
        if noise:
            view = add_noise(view, noise, self.episode["seed"], self.episode["views"])
        self.episode["views"] += 1
        encoded = encode_view(view)
        if self.inspection:
            # Keep exactly the RGB samples the policy saw, including configured noise.
            size = len(encoded["rgb_png"])
            if self._camera_bytes + size <= 32 * 1024 * 1024:
                self._camera_bytes += size
                self._camera_samples.append({k: encoded[k] for k in ("camera", "step", "stamp", "rgb_png")})
            else:
                self._omitted_samples += 1
        return encoded

    def op_read(self, device: str) -> dict:
        """Latest sample from a device on the bus (arm, gripper, tracker). Check `stamp`."""
        return self.rig.read(device)

    def op_claim(self, kind: str, **fields) -> dict:
        self.rig.claim(kind, **fields)
        return {}

    def op_mark(self, label: str) -> dict:
        self.rig.mark(label)
        if self.inspection:
            self._marks.append({"step": self._snapshots[-1]["step"], "label": label})
        return {}

    # -- steps --

    def op_step_begin(self, name: str, inputs: dict | None = None, parent: str | None = None) -> dict:
        self._gate()
        self._flush()
        self.op_mark(name)
        step = {"name": name, "inputs": inputs or {}, "parent": parent, "status": "running",
                "begin": self._state(), "t0": time.monotonic()}
        step["keyframe_before"] = self._keyframe(name, "before")
        self.episode["open"][name] = step
        self.emit("step_begin", name=name, parent=parent, inputs=step["inputs"], state=step["begin"],
                  keyframe=step["keyframe_before"])
        return {}

    def op_step_end(self, name: str, status: str = "ok", result=None, checks=None, overlays=None,
                    error: str | None = None) -> dict:
        step = self.episode["open"].pop(name, None)
        if step is None:
            raise PolicyError(f"step_end for '{name}', which was not begun.")
        self._flush()
        step.update(status=status, result=result or {}, checks=checks or {}, overlays=overlays or [],
                    error=error, end=self._state(), seconds=round(time.monotonic() - step.pop("t0"), 3))
        step["keyframe_after"] = self._keyframe(name, "after")
        self.episode["steps"].append(step)
        self.emit("step_end", **{k: v for k, v in step.items() if k not in ("begin",)})
        return {}

    def _capture(self, camera: str) -> dict:
        """A camera view with the privileged parts removed, from the backend or the studio."""
        names = self.camera_spec.get("names", ["overhead", "wrist"])
        if camera not in names:
            raise PolicyError(f"No camera '{camera}' on this rig. Available cameras are {', '.join(names)}.")
        if self.backend_captures:
            return decode_backend_capture(self.backend.request("capture", camera=camera), self.episode["seed"])
        self._flush()
        raw = self._browser("capture", camera=camera)
        view = decode_capture(base64.b64decode(raw["zip"]), self.episode["seed"])
        if self.calibration:
            self._check_capture(camera, view)
        return view

    def _check_capture(self, camera: str, view: dict) -> None:
        spec = self.calibration[camera]
        width, height = spec["width"], spec["height"]
        focal = height / (2 * math.tan(math.radians(spec["fov"]) / 2))
        expected = [[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]]
        if view["camera"] != camera or (view["width"], view["height"]) != (width, height) or any(
            not math.isclose(view["K"][i][j], expected[i][j], abs_tol=1e-7)
            for i in range(3) for j in range(3)
        ):
            raise PolicyError("Captured camera calibration differs from the project.")
        tick = self._state()["step"]
        if view["step"] != tick or view["stamp"] != tick / self.rig.task["control_hz"]:
            raise PolicyError(f"Stale camera sample at tick {view['step']}, expected {tick}.")

    def _keyframe(self, name: str, when: str):
        if not (self.keyframes and self.camera_spec) or self.rig.done:
            return None
        names = self.camera_spec.get("names", ["overhead"])
        try:
            view = self._capture("overhead" if "overhead" in names else names[0])
        except (BackendError, PolicyError):
            return None
        index = len(self.episode["steps"]) + len(self.episode["open"])
        file = f"episode-{self.episode['seed']}/keyframes/{index:03d}-{when}.png"
        (self.out_dir / file).parent.mkdir(exist_ok=True)
        (self.out_dir / file).write_bytes(view["rgb_png"])
        return {"file": file, "K": view["K"], "world_from_optical": view["world_from_optical"],
                "width": view["width"], "height": view["height"]}


def _summary(step: dict) -> dict:
    return {"name": step["name"], "status": step["status"], "seconds": step.get("seconds"),
            "failed_checks": [k for k, v in (step.get("checks") or {}).items()
                              if isinstance(v, dict) and not v.get("ok", True)]}


def _public_report(report: dict) -> dict:
    keep = ("seed", "outcome", "success", "progress", "policy_steps", "first_failed_step", "goal",
            "goal_error_m", "beliefs", "returned_early", "app_error", "events")
    return {k: report.get(k) for k in keep}


def _tail(process) -> str:
    if process.poll() is None:
        return ""
    return (process.stderr.read() or "")[-1500:]


# --- HTTP ------------------------------------------------------------------------------------


def _handler(session: LiveSession):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, payload, status=200):
            body = json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _file(self, path: Path, content_type: str):
            body = path.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            length = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(length) or b"{}")

        def do_GET(self):  # noqa: N802
            url = urlparse(self.path)
            query = parse_qs(url.query)
            if url.path == "/":
                return self._file(VIEWER, "text/html; charset=utf-8")
            if url.path == "/studio.html":
                return self._file(session.studio, "text/html; charset=utf-8")
            if url.path == "/api/browser/next":
                if self.headers.get("X-RAH-Viewer") != session.browser_key:
                    return self.send_error(403)
                command = session.channel.next_command(float(query.get("timeout", ["20"])[0]),
                                                       reconnect=query.get("resume") == ["1"])
                return self._json(command or {})
            if url.path == "/api/events":
                return self._json({"events": session.events_since(int(query.get("since", ["0"])[0]))})
            if url.path.startswith("/files/"):
                path = (session.out_dir / url.path[len("/files/"):]).resolve()
                if session.out_dir.resolve() in path.parents and path.is_file():
                    return self._file(path, "image/png")
            self.send_error(404)

        def do_POST(self):  # noqa: N802
            url = urlparse(self.path)
            try:
                body = self._body()
            except json.JSONDecodeError:
                return self._json({"ok": False, "error": "invalid JSON"}, 400)
            if url.path == "/api/browser/result":
                if self.headers.get("X-RAH-Viewer") != session.browser_key:
                    return self.send_error(403)
                session.channel.deliver(body)
                return self._json({"ok": True})
            if url.path == "/api/control":
                return self._json({"ok": True, "result": session.set_control(body.get("action"), body.get("value"))})
            if url.path == "/api/policy":
                try:
                    return self._json({"ok": True, "result": session.call(body.get("op"), body.get("args") or {})})
                except EpisodeOver as error:
                    return self._json({"ok": False, "episode_over": True, "error": str(error)})
                except (PolicyError, BackendError, TypeError, ValueError) as error:
                    return self._json({"ok": False, "error": f"{type(error).__name__}: {error}"})
            self.send_error(404)

    return Handler


def _sealed(out_dir: Path) -> Path:
    """Where a blind run keeps the evaluator's ground truth: beside the runs, not inside one."""
    return out_dir.parent / SEALED_DIR / out_dir.name


def _save_episode(out_dir: Path, manifest: dict, task: dict, seed: int, episode: dict,
                  blind: bool = False) -> dict:
    directory = out_dir / f"episode-{seed}"
    full = _sealed(out_dir) if blind else out_dir
    if blind:
        (full / f"episode-{seed}").mkdir(parents=True, exist_ok=True)
        with (directory / "trace.jsonl").open("w", encoding="utf-8") as handle:
            for row in episode["trace"]:
                handle.write(json.dumps(blind_trace_row(row)) + "\n")
    with (full / f"episode-{seed}" / "trace.jsonl").open("w", encoding="utf-8") as handle:
        for row in episode["trace"]:
            handle.write(json.dumps(row) + "\n")
    if episode["replay"]:
        replay = {"rig": manifest["name"], "task": task["name"], "instruction": task["instruction"],
                  "seed": seed, **episode["replay"], "report": episode["report"],
                  "checkpoints": [[row["step"], row["objects"]] for row in episode["trace"]]}
        (full / f"episode-{seed}.replay.json").write_text(json.dumps(replay), encoding="utf-8")
    return episode["report"]


def run_policy(manifest: dict, task: dict, policy: str, seeds: list[int], out_dir: Path, *, headless: bool,
               speed: float, step_mode: bool, timeout_s: float, split: str, note: str, keep_open: bool,
               record: Path | None = None, frames: int = 0, keyframes: bool | None = None,
               jobs: int = 1, blind: bool = False, inspection: bool = False) -> dict:
    """Run a policy program once per seed and write the run directory.

    Watched (not headless, or recording): one session, episodes in order, a live page.
    Batch (headless): up to `jobs` sessions side by side, each with its own simulator.
    Blind: the run directory gets only what a real cell would report; the evaluator's ground
    truth goes to `<runs>/.sealed/<run>/` (see `runner.blind_report`).
    """
    policy_path = Path(policy).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    command = [sys.executable, str(policy_path)]
    watched = not headless or record is not None
    jobs = 1 if watched else max(1, min(jobs, len(seeds)))

    def new_session() -> LiveSession:
        made = LiveSession(manifest, task, out_dir, headless=headless, speed=speed, step_mode=step_mode,
                           record=record, frames=frames, keyframes=keyframes)
        made.blind = blind
        made.inspection = inspection
        return made

    reports: dict[int, dict] = {}
    session = new_session()
    try:
        url = session.start()
        if not headless:
            print(f"Live page: {url}", flush=True)
        backend_info = session.backend.info
        if jobs == 1:
            for seed in seeds:
                episode = session.run_episode(seed, command, policy_path.parent, timeout_s)
                reports[seed] = _save_episode(out_dir, manifest, task, seed, episode, blind)
        else:
            pending: queue.Queue = queue.Queue()
            for seed in seeds:
                pending.put(seed)
            errors: list[BaseException] = []

            def worker(own: LiveSession | None) -> None:
                mine = own
                try:
                    if mine is None:
                        mine = new_session()
                        mine.start()
                    while not errors:
                        try:
                            seed = pending.get_nowait()
                        except queue.Empty:
                            return
                        episode = mine.run_episode(seed, command, policy_path.parent, timeout_s)
                        reports[seed] = _save_episode(out_dir, manifest, task, seed, episode, blind)
                except BaseException as error:  # noqa: BLE001 - reported from the main thread
                    errors.append(error)
                finally:
                    if mine is not None and mine is not own:
                        mine.close()

            threads = [threading.Thread(target=worker, args=(session if i == 0 else None,)) for i in range(jobs)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            if errors:
                raise errors[0]

        episodes = [reports[seed] for seed in seeds]
        mode = "live" if watched else "batch"
        summary = {
            "rig": manifest["name"], "task": task["name"], "instruction": task["instruction"],
            "app": str(policy_path),
            "app_digest": app_digest(policy_path), "split": split, "note": note, "mode": mode,
            "backend": backend_info,
            "succeeded": sum(e["success"] for e in episodes),
            "mean_progress": round(sum(e["progress"] for e in episodes) / len(episodes), 3),
            "episodes": episodes,
        }
        entry = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "run": out_dir.name,
                 **{k: summary[k] for k in ("rig", "task", "split", "app_digest", "note", "succeeded", "mean_progress")},
                 "mode": mode, "episodes": len(episodes),
                 "outcomes": {str(e["seed"]): e["outcome"] for e in episodes}}
        if blind:
            sealed = _sealed(out_dir)
            (sealed / "report.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            with (sealed.parent / "ledger.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps({**entry, "blind": True}) + "\n")
            summary = blind_summary(summary)
            entry = {**{k: v for k, v in entry.items() if k != "mean_progress"}, "blind": True,
                     "outcomes": {str(e["seed"]): e["outcome"] for e in summary["episodes"]}}
        (out_dir / "report.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        with (out_dir.parent / "ledger.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(entry) + "\n")
        session.emit("session_end", succeeded=summary["succeeded"], episodes=len(episodes))
        if keep_open and not headless:
            print("Run finished. The live page stays open; press Ctrl-C to close it.", flush=True)
            try:
                while session.browser.poll() is None:
                    time.sleep(0.5)
            except KeyboardInterrupt:
                pass
        return summary
    finally:
        session.close()


def run_live(*args, **kwargs) -> dict:
    """Kept for callers of the first release of `rah live`."""
    return run_policy(*args, **kwargs)
