"""Conformance checks: does a backend implement the protocol as PROTOCOL.md specifies?

    python -m robot_env_protocol.conformance --rig path/to/rig.json
    robot-env-conformance --rig path/to/rig.json          # once the package is installed

The rig manifest names the backend and the robot. Each check starts from a fresh `reset`; the
report lists PASS, FAIL or SKIP per check, and the exit code is 1 if anything failed. The
checks only use the protocol, so they run against any adapter, including one for a real robot
(where the ground-truth checks are skipped or fail by design: see PROTOCOL.md).
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import struct
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path

from .. import schema
from ..client import Backend, BackendError

TASK = {"task": "transfer", "object": "blocks", "objectCount": 3, "randomize": True, "maxSteps": 600}
# Keys that carry ground truth. None may appear in a reply on the device channel.
EVALUATOR_KEYS = {"success", "outcome", "progress", "goal_error_m", "error_m", "events", "milestones", "beliefs",
                  "relations", "holds"}


class CheckFailed(AssertionError):
    pass


class Skip(Exception):
    pass


def expect(condition: bool, message: str) -> None:
    if not condition:
        raise CheckFailed(message)


@dataclass
class Context:
    backend: Backend
    rig: dict
    seed: int
    devices: dict = field(default_factory=dict)

    def reset(self, scene: dict | None = None, **fields) -> dict:
        return self.backend.request("reset", scene=scene or TASK, seed=self.seed, **fields)

    def refused(self, op: str, **fields) -> bool:
        try:
            self.backend.request(op, **fields)
        except BackendError:
            return True
        return False

    def finish(self) -> dict:
        return self.backend.request("finish")

    def move_to(self, position, ticks: int = 90) -> dict:
        joints = self.backend.request("call", device="arm", method="ik", params={"position": position})["position"]
        self.backend.request("write", device="arm", command={"position": joints})
        for _ in range(ticks):
            if self.backend.request("step", n=1)["done"]:
                break
        return self.backend.request("read", device="arm")


def _schema(value, name: str) -> None:
    problems = schema.errors(value, schema.load(name))
    expect(not problems, f"does not match schemas/{name}.json: " + "; ".join(problems[:5]))


def _no_ground_truth(value, where: str) -> None:
    def walk(v, path):
        if isinstance(v, dict):
            for k, sub in v.items():
                expect(k not in EVALUATOR_KEYS, f"{where} has evaluator key '{k}' at {path}")
                walk(sub, f"{path}.{k}")
        elif isinstance(v, list):
            for i, sub in enumerate(v):
                walk(sub, f"{path}[{i}]")
    walk(value, "$")


# --- checks ----------------------------------------------------------------------------------


def check_hello(ctx: Context) -> None:
    """hello reports protocol 1, the backend, its robots, the control rate and a fidelity line."""
    info = ctx.backend.info
    _schema(info, "hello")
    expect(info["control_hz"] > 0, "control_hz must be positive")
    expect(info["fidelity"].strip() != "", "fidelity must say what the simulation is and is not")
    expect(ctx.rig["robot"] in info["robots"], f"robot '{ctx.rig['robot']}' is not in hello.robots {info['robots']}")


def check_devices(ctx: Context) -> None:
    """configure describes an arm and a gripper with consistent limits."""
    configured = ctx.backend.request("configure", rig=ctx.rig)
    _schema(configured, "devices")
    ctx.devices = configured["devices"]
    for joint in ctx.devices["arm"]["joints"]:
        expect(joint["lower"] < joint["upper"], f"joint {joint['name']}: lower must be below upper")
    g = ctx.devices["gripper"]
    expect(g["lower"] < g["upper"], "gripper: lower must be below upper")
    for key in ("open", "closed"):
        expect(g["lower"] - 1e-6 <= g[key] <= g["upper"] + 1e-6, f"gripper: {key} must lie within [lower, upper]")
    expect(g["open"] != g["closed"], "gripper: open and closed must differ")


def check_layout(ctx: Context) -> None:
    """reset returns a public layout: goal relations naming real parts and targets."""
    result = ctx.reset()
    _schema(result, "layout")
    layout = result["layout"]
    expect(len(layout["parts"]) == TASK["objectCount"], f"expected {TASK['objectCount']} parts, got {len(layout['parts'])}")
    names = {p["name"] for p in layout["parts"]} | {t["name"] for t in layout["targets"]}
    for g in layout["goal"]:
        expect(g["a"] in names and g["b"] in names, f"goal {g} names something not in the layout")
    expect(result["step_budget"] > 0, "step_budget must be positive")
    expect(result["control_hz"] == ctx.backend.info["control_hz"], "reset and hello disagree on control_hz")
    _no_ground_truth(result, "the reset result")
    ctx.finish()


def check_world_frame(ctx: Context) -> None:
    """The world is +Y up with the bench at y = 0: a target sits half a part above y = 0, and the
    arm starts at the layout's home point."""
    layout = ctx.reset()["layout"]
    for target, part in zip(layout["targets"], layout["parts"]):
        if layout["goal"] and layout["goal"][0]["rel"] == "at":
            expect(abs(target["position"][1] - part["height_m"] / 2) < 0.006,
                   f"{target['name']} is at y = {target['position'][1]:.3f}; a part resting on a +Y-up bench "
                   f"at y = 0 has its centre at {part['height_m'] / 2:.3f}")
            break
    tcp = ctx.backend.request("read", device="arm")["tcp"]
    expect(math.dist(tcp, layout["home_tcp"]) < 0.005, f"the tool starts at {tcp}, not at home_tcp {layout['home_tcp']}")
    expect(tcp[1] > 0, "the tool starts below the bench")
    ctx.finish()


def check_reads(ctx: Context) -> None:
    """Device reads have the documented fields, in range, stamped at time 0 after reset."""
    ctx.reset()
    arm = ctx.backend.request("read", device="arm")
    joints = ctx.devices["arm"]["joints"]
    expect(len(arm["position"]) == len(joints), "arm position must have one value per joint")
    for value, joint in zip(arm["position"], joints):
        expect(joint["lower"] - 0.03 <= value <= joint["upper"] + 0.03, f"joint {joint['name']} reads {value}, outside its limits")
    expect(len(arm["tcp"]) == 3 and all(map(math.isfinite, arm["tcp"])), "arm tcp must be 3 finite numbers")
    expect(arm["stamp"] == 0, "the first read after reset must be stamped 0")
    gripper = ctx.backend.request("read", device="gripper")
    expect(isinstance(gripper["object_detected"], bool), "gripper object_detected must be a boolean")
    g = ctx.devices["gripper"]
    expect(g["lower"] - 0.01 <= gripper["position"] <= g["upper"] + 0.01, "gripper position outside its limits")
    for reply, name in ((arm, "arm"), (gripper, "gripper")):
        _no_ground_truth(reply, f"read {name}")
    if "tracker" in ctx.devices:
        sample = ctx.backend.request("read", device="tracker")
        expect(len(sample["objects"]) == TASK["objectCount"], "the tracker must report every part")
    ctx.finish()


def check_time(ctx: Context) -> None:
    """Time advances only on step, by 1 / control_hz per tick."""
    ctx.reset()
    hz = ctx.backend.info["control_hz"]
    result = ctx.backend.request("step", n=3)
    expect(result["step"] == 3, f"after step n=3 the step counter is {result['step']}")
    expect(abs(result["stamp"] - 3 / hz) < 1e-9, f"stamp {result['stamp']} after 3 ticks at {hz} Hz")
    expect(result["done"] is False, "a fresh episode must not be done after 3 ticks")
    expect(ctx.backend.request("read", device="arm")["stamp"] == result["stamp"], "reads must carry the current stamp")
    ctx.finish()


def check_ik_fk(ctx: Context) -> None:
    """ik reaches a point just above the first target, fk agrees, and the arm gets there when
    commanded. (3 cm up: a small arm's top-down reach ends not far above its targets.)"""
    layout = ctx.reset()["layout"]
    t = layout["targets"][0]["position"]
    point = [t[0], t[1] + 0.03, t[2]]
    solution = ctx.backend.request("call", device="arm", method="ik", params={"position": point})
    expect(solution["residual"] < 0.002, f"ik residual {solution['residual']:.4f} m for a point above a target")
    expect(len(solution["position"]) == len(ctx.devices["arm"]["joints"]), "ik must return one value per joint")
    tcp = ctx.backend.request("call", device="arm", method="fk", params={"position": solution["position"]})["tcp"]
    expect(math.dist(tcp, point) < 0.002, f"fk(ik(p)) is {math.dist(tcp, point) * 1000:.1f} mm from p")
    reached = ctx.move_to(point)["tcp"]
    expect(math.dist(reached, point) < 0.01, f"commanded to {point}, the tool reached {reached}")
    ctx.finish()


def check_gripper(ctx: Context) -> None:
    """The gripper moves toward a commanded opening and back."""
    ctx.reset()
    g = ctx.devices["gripper"]
    start = ctx.backend.request("read", device="gripper")["position"]
    middle = (g["open"] + g["closed"]) / 2
    ctx.backend.request("write", device="gripper", command={"position": middle})
    ctx.backend.request("step", n=60)
    now = ctx.backend.request("read", device="gripper")["position"]
    expect(abs(now - middle) < abs(start - middle) / 2, f"commanded {middle:.3f}, the jaw went from {start:.3f} to {now:.3f}")
    ctx.finish()


def check_determinism(ctx: Context) -> None:
    """The same seed and the same requests give the same replies and the same trace."""
    runs = []
    for _ in range(2):
        layout = ctx.reset()["layout"]
        t = layout["targets"][0]["position"]
        arm = ctx.move_to([t[0], t[1] + 0.06, t[2]], ticks=30)
        runs.append((arm, ctx.backend.request("read", device="gripper"), ctx.finish()["trace"]))
    expect(runs[0][0] == runs[1][0], "arm reads differ between two identical episodes")
    expect(runs[0][1] == runs[1][1], "gripper reads differ between two identical episodes")
    expect(runs[0][2] == runs[1][2], "traces differ between two identical episodes")


def check_refusals(ctx: Context) -> None:
    """Bad requests are refused with an error, and the backend stays usable."""
    ctx.reset()
    expect(ctx.refused("write", device="arm", command={"position": [0.0]}), "a wrong-length arm command was accepted")
    expect(ctx.refused("no_such_op"), "an unknown op was accepted")
    expect(ctx.refused("read", device="no_such_device"), "a read of an unknown device was accepted")
    expect("position" in ctx.backend.request("read", device="arm"), "the backend stopped answering after a refusal")
    ctx.finish()
    for key in ("spawn", "vary"):
        expect(ctx.refused("reset", scene={**TASK, key: {}}, seed=ctx.seed),
               f"scene.{key} was accepted; it is expanded by the harness and a backend must refuse it")


def check_evaluator_channel(ctx: Context) -> None:
    """Claims are answered with nothing and scored in the report; the report has its documented shape."""
    ctx.reset()
    expect(ctx.backend.request("claim", kind="object_position", id=0, position=[5.0, 5.0, 5.0]) == {},
           "a claim must be answered with an empty result")
    expect(ctx.backend.request("claim", kind="holding", id=None) == {}, "a claim must be answered with an empty result")
    ctx.backend.request("step", n=10)
    finished = ctx.finish()
    _schema(finished, "report")
    report = finished["report"]
    expect(report["beliefs"]["checked"] == 2, f"two claims were made, the report counts {report['beliefs']['checked']}")
    expect((report["beliefs"]["max_position_error_m"] or 0) > 1.0, "a claim 5 m away was not scored as wrong")
    expect(report["success"] is False, "an episode in which nothing moved was reported a success")
    expect(len(finished["trace"][0]["objects"]) == TASK["objectCount"], "trace rows must list every part")
    if not ctx.backend.capabilities.get("replay"):
        expect(finished.get("replay") is None, "replay must be null without the replay capability")


def check_spawn_positions(ctx: Context) -> None:
    """scene.spawnPositions puts the parts where asked."""
    if "spawnPositions" not in ctx.backend.capabilities.get("scene", ["spawnPositions"]):
        raise Skip("the backend does not list spawnPositions")
    layout = ctx.reset()["layout"]
    x0 = layout["targets"][0]["position"][0]
    spots = [[x0 - 0.1 - 0.01 * i, 0.0, layout["targets"][i]["position"][2]] for i in range(TASK["objectCount"])]
    ctx.reset({**TASK, "randomize": False, "spawnPositions": spots})
    start = ctx.finish()["trace"][0]["objects"]
    for i, (got, want) in enumerate(zip(start, spots)):
        expect(math.hypot(got[0] - want[0], got[2] - want[2]) < 0.004, f"part {i} started at {got}, asked for {want}")


def _decode(raw: dict, key: str, fmt: str) -> list:
    data = base64.b64decode(raw[key])
    return list(struct.unpack(f"<{len(data) // 4}{fmt}", data))


def check_capture(ctx: Context) -> None:
    """capture returns calibrated images: a part's true top centre projects onto that part's
    pixels, and the depth there back-projects to within 5 mm of it."""
    names = ((ctx.rig.get("peripherals") or {}).get("cameras") or {}).get("names", [])
    if not ctx.backend.capabilities.get("capture"):
        raise Skip("the backend has no capture capability")
    if not names:
        raise Skip("the rig has no cameras")
    layout = ctx.reset()["layout"]
    views = [ctx.backend.request("capture", camera=name) for name in names]
    truth = ctx.finish()["trace"][0]["objects"]
    checked = 0
    for raw in views:
        _schema(raw, "capture")
        w, h = raw["width"], raw["height"]
        depth, segments = _decode(raw, "depth", "f"), _decode(raw, "segments", "I")
        expect(len(depth) == w * h and len(segments) == w * h, f"{raw['camera']}: depth and segments must be width x height")
        expect(set(segments) <= {0, 1, 2, *raw["object_ids"]}, f"{raw['camera']}: unexpected segment IDs")
        m = raw["world_from_optical"]
        rot = [[m[r][c] for c in range(3)] for r in range(3)]
        for a in range(3):
            for b in range(3):
                dot = sum(rot[k][a] * rot[k][b] for k in range(3))
                expect(abs(dot - (1.0 if a == b else 0.0)) < 1e-4, f"{raw['camera']}: world_from_optical is not a rotation")
        fx, fy, cx, cy = raw["K"][0][0], raw["K"][1][1], raw["K"][0][2], raw["K"][1][2]
        for i, centre in enumerate(truth):
            top = [centre[0], centre[1] + layout["parts"][i]["height_m"] / 2, centre[2]]
            d = [top[k] - m[k][3] for k in range(3)]
            x, y, z = (sum(rot[k][c] * d[k] for k in range(3)) for c in range(3))
            if z <= 0:
                continue
            u, v = fx * x / z + cx - 0.5, fy * y / z + cy - 0.5
            if not (0 <= u < w and 0 <= v < h):
                continue
            index = int(round(v)) * w + int(round(u))
            if segments[index] != raw["object_ids"][i]:
                continue  # hidden behind something: nothing to check
            zz = depth[index]
            back = [m[r][0] * (u + 0.5 - cx) * zz / fx + m[r][1] * (v + 0.5 - cy) * zz / fy + m[r][2] * zz + m[r][3]
                    for r in range(3)]
            expect(math.dist(back, top) < 0.005, f"{raw['camera']}: part {i} back-projects {math.dist(back, top) * 1000:.1f} mm "
                                                 "from its true top centre")
            checked += 1
    if not checked:
        raise Skip("no part was visible to check calibration against")


CHECKS = [check_hello, check_devices, check_layout, check_world_frame, check_reads, check_time, check_ik_fk,
          check_gripper, check_determinism, check_refusals, check_evaluator_channel, check_spawn_positions,
          check_capture]


@dataclass
class Result:
    check: str
    status: str  # PASS, FAIL or SKIP
    detail: str = ""


def run(rig: dict, seed: int = 3) -> list[Result]:
    """Run every check against the backend the rig names. `check_devices` runs first and
    configures the rig; a failure there stops the run."""
    results: list[Result] = []
    with Backend(rig["backend"]) as backend:
        ctx = Context(backend, rig, seed)
        for check in CHECKS:
            name = check.__name__.removeprefix("check_")
            try:
                check(ctx)
                results.append(Result(name, "PASS"))
            except Skip as reason:
                results.append(Result(name, "SKIP", str(reason)))
            except (CheckFailed, BackendError, KeyError, TypeError, ValueError) as error:
                detail = str(error) if isinstance(error, (CheckFailed, BackendError)) else traceback.format_exc(limit=2)
                results.append(Result(name, "FAIL", detail.strip()))
                if check is check_devices:
                    break
                try:
                    backend.request("finish")  # close an episode a failed check left open
                except BackendError:
                    pass
    return results


def format_results(results: list[Result]) -> str:
    lines = [f"{r.status:<5} {r.check}" + (f": {r.detail}" if r.detail else "") for r in results]
    counts = {s: sum(r.status == s for r in results) for s in ("PASS", "FAIL", "SKIP")}
    lines.append(f"{counts['PASS']} passed, {counts['FAIL']} failed, {counts['SKIP']} skipped")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="robot-env-conformance", description=__doc__.splitlines()[0])
    parser.add_argument("--rig", required=True, help="Path to a rig manifest (JSON) naming the backend and robot.")
    parser.add_argument("--seed", type=int, default=3)
    args = parser.parse_args(argv)
    rig = json.loads(Path(args.rig).read_text(encoding="utf-8"))
    results = run(rig, args.seed)
    print(format_results(results))
    return 1 if any(r.status == "FAIL" for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
