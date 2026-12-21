"""Studio's bounded Python subset. Treat the syntax tree as data, never as executable code."""
import ast
import json
import math
import operator
import resource
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent / "robot-env-protocol")]

from rah import policy as p
from rah.backend import Backend
from rah.live.session import LiveSession
from rah.observations import benchmark_profile, tracker_context, tracker_sample
from rah.rig import EpisodeOver, Rig, load_rig


OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
       ast.Lt: operator.lt, ast.Gt: operator.gt, ast.LtE: operator.le, ast.GtE: operator.ge,
       ast.Eq: operator.eq, ast.NotEq: operator.ne}
CALLS = {"p.connect": p.connect, "p.read": p.read, "p.state": p.state, "p.wait": p.wait,
         "p.mount_to_world": p.mount_to_world, "p.move_to": p.move_to, "p.gripper": p.gripper,
         "p.close_until_contact": p.close_until_contact, "p.finish": p.finish,
         "abs": abs, "len": len, "range": range}
METHODS = {"ctx.part", "ctx.target", "s.check", "s.require"}
ALLOWED = (ast.Module, ast.ImportFrom, ast.alias, ast.Expr, ast.Assign, ast.Name, ast.Load, ast.Store,
           ast.If, ast.For, ast.With, ast.withitem, ast.Constant, ast.Subscript, ast.List, ast.Tuple,
           ast.Call, ast.Attribute, ast.keyword, ast.BinOp, ast.UnaryOp, ast.USub, ast.Not,
           ast.Compare, *OPS)


def path(node):
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
        return node.value.id + "." + node.attr
    return ""


def parse(source):
    if not isinstance(source, str) or not 1 <= len(source.encode()) <= 16384 or not source.isascii():
        raise ValueError("Use 1–16384 bytes of ASCII Python.")
    tree = ast.parse(source)
    nodes = list(ast.walk(tree))
    if len(nodes) > 1600:
        raise ValueError("Policy too complex.")
    if not tree.body or ast.unparse(tree.body[0]) != "from rah import policy as p":
        raise ValueError("Start with from rah import policy as p")
    for n in nodes:
        reason = None
        if not isinstance(n, ALLOWED) or isinstance(n, ast.ImportFrom) and n is not tree.body[0]:
            reason = type(n).__name__
        elif isinstance(n, ast.Call) and path(n.func) not in (*CALLS, *METHODS, "p.step"):
            reason = "call " + path(n.func)
        elif isinstance(n, ast.Attribute) and path(n) not in (*CALLS, *METHODS, "p.step", "ctx.layout", "ctx.devices"):
            reason = "attribute " + n.attr
        elif isinstance(n, ast.keyword) and (not n.arg or n.arg.startswith("_")):
            reason = "keyword"
        elif isinstance(n, ast.Constant) and type(n.value) not in (float, int, str, bool, type(None)):
            reason = "literal"
        elif isinstance(n, ast.With):
            item = n.items[0]
            if (len(n.items) != 1 or not isinstance(item.context_expr, ast.Call)
                    or path(item.context_expr.func) != "p.step" or path(item.optional_vars) != "s"):
                reason = 'use with p.step("name") as s'
        if reason:
            raise ValueError(f"Line {n.lineno}: unsupported {reason}.")
    return tree.body[1:]


def bounded_range(*args):
    values = range(*args)
    if len(values) > 64:
        raise ValueError("Range exceeds 64 entries.")
    return values


def number(value):
    if type(value) not in (int, float) or not -1000000 <= value <= 1000000:
        raise ValueError("Expected a bounded number.")
    return value


class Interpreter:
    def __init__(self, context):
        self.context = context
        self.variables = {}
        self.budget = 12000
        self.line = 1
        self.last_motion = None
        self.lookup_failed = False
        self.step = None

    def tick(self, node):
        self.line = node.lineno
        self.budget -= 1
        if self.budget < 0:
            raise ValueError("Policy operation budget exceeded.")

    def value(self, n):
        self.tick(n)
        if isinstance(n, ast.Constant):
            if type(n.value) in (float, int):
                return number(n.value)
            if isinstance(n.value, str) and len(n.value) > 160:
                raise ValueError("Text must fit in 160 characters.")
            return n.value
        if isinstance(n, ast.Name):
            return self.variables[n.id]
        if isinstance(n, ast.Attribute):
            return {"ctx.devices": self.context.devices, "ctx.layout": self.context.layout}[path(n)]
        if isinstance(n, ast.Subscript):
            container, key = self.value(n.value), self.value(n.slice)
            self.line = n.lineno
            try:
                return container[key]
            except (KeyError, IndexError, TypeError):
                self.lookup_failed = container is self.last_motion and isinstance(container, dict)
                raise
        if isinstance(n, (ast.List, ast.Tuple)):
            items = [self.value(x) for x in n.elts]
            if len(items) > 32 or any(type(x) not in (str, int, float, bool) for x in items):
                raise ValueError("Use flat lists of up to 32 scalar values.")
            return items
        if isinstance(n, ast.UnaryOp):
            x = self.value(n.operand)
            return not x if isinstance(n.op, ast.Not) else -number(x)
        if isinstance(n, ast.Compare) and len(n.ops) == 1:
            return OPS[type(n.ops[0])](self.value(n.left), self.value(n.comparators[0]))
        if isinstance(n, ast.BinOp):
            return number(OPS[type(n.op)](number(self.value(n.left)), number(self.value(n.right))))
        if isinstance(n, ast.Call):
            name = path(n.func)
            args = [self.value(a) for a in n.args]
            kwargs = {k.arg: self.value(k.value) for k in n.keywords}
            self.line = n.lineno
            if name in ("s.check", "s.require"):
                if not self.step or len(args) != 2 or not isinstance(args[0], str) or kwargs:
                    raise ValueError("Expected s.check(label, condition) inside a step.")
                return (self.step.check if name == "s.check" else self.step.require)(*args)
            if name == "range":
                return bounded_range(*args)
            if name == "ctx.target":
                return self.context.target(*args, **kwargs)
            if name == "ctx.part":
                return self.context.part(*args, **kwargs)
            result = CALLS[name](*args, **kwargs)
            if name in ("p.gripper", "p.close_until_contact", "p.move_to"):
                self.last_motion = result
            return result
        raise ValueError("Unsupported expression.")

    def assign(self, target, value):
        if isinstance(target, ast.Name) and target.id not in ("p", "s", "ctx"):
            self.variables[target.id] = value
        elif isinstance(target, ast.Tuple) and len(target.elts) == len(value):
            for item, entry in zip(target.elts, value):
                self.assign(item, entry)
        else:
            raise ValueError("Assign a variable or unpack a tuple.")

    def block(self, statements):
        for n in statements:
            self.tick(n)
            if isinstance(n, ast.Expr):
                self.value(n.value)
            elif isinstance(n, ast.Assign) and len(n.targets) == 1:
                if path(n.targets[0]) == "ctx" and ast.unparse(n.value) == "p.connect()":
                    continue
                self.assign(n.targets[0], self.value(n.value))
            elif isinstance(n, ast.If):
                self.block(n.body if self.value(n.test) else n.orelse)
            elif isinstance(n, ast.For) and not n.orelse:
                seq = self.value(n.iter)
                if not isinstance(seq, (list, range)) or len(seq) > 64:
                    raise ValueError("Loops require at most 64 entries.")
                for item in seq:
                    self.assign(n.target, item)
                    self.block(n.body)
            elif isinstance(n, ast.With):
                call = n.items[0].context_expr
                if self.step or len(call.args) != 1 or call.keywords:
                    raise ValueError("Use a single step name without nesting.")
                name = self.value(call.args[0])
                if not isinstance(name, str) or not 1 <= len(name) <= 80:
                    raise ValueError("Expected a short step name.")
                with p.step(name) as self.step:
                    self.block(n.body)
                self.step = None
            else:
                raise ValueError("Unsupported statement.")


class StudioSession(LiveSession):
    """Send measured frames to the companion only, never to the policy interpreter."""

    profile = None

    def call(self, op, args):
        if self.profile:
            if op not in {"context", "state", "read", "move_to", "gripper", "close_until_contact",
                          "wait", "step_begin", "step_end"}:
                raise ValueError("Primitive unavailable in benchmark mode.")
            if op == "context":
                return tracker_context(super().call(op, args))
        return super().call(op, args)

    def start_trace(self, interpreter):
        self.interpreter = interpreter
        self.pending = [] if self.compact and not self.record else [self.backend.request("studioFrame")]
        self.readings = []
        self.tick = 0
        self.flush_trace()

    def flush_trace(self):
        if self.record:
            return
        if self.pending or self.readings:
            print(json.dumps({"frames": self.pending, "readings": self.readings},
                             separators=(",", ":"), allow_nan=False), flush=True)
            self.pending.clear()
            self.readings.clear()

    def op_read(self, device):
        if self.profile and device not in self.profile.devices:
            raise ValueError("Device unavailable in benchmark mode.")
        if device == "tracker":
            if self.tracker_reads >= self.read_budget:
                self.read_limit_hit = True
                raise ValueError("Tracker read budget exceeded.")
            self.tracker_reads += 1
        sample = super().op_read(device)
        if self.profile:
            return tracker_sample(device, sample)
        if self.compact:
            return sample
        if device == "tracker":
            self.readings.append({"tick": self.tick, "stamp": sample["stamp"],
                                  "positions": [obj["position"] for obj in sample["objects"]]})
            if len(self.readings) >= 16:
                self.flush_trace()
        return sample

    def _advance(self, n=1):
        if self.compact and not self.record:
            return super()._advance(n)
        result = self.backend.request("step", n=n, studioFrames=True)
        self.rig.done = result["done"]
        self.tick = result["step"]
        name = next(iter(self.episode["open"]), None)
        for frame in result["frames"]:
            frame.update(step=name, line=self.interpreter.line)
            self.pending.append(frame)
        if len(self.pending) >= 6:
            self.flush_trace()
        return {"step": self.tick, "done": self.rig.done}


def run(request, *, record=False):
    statements = parse(request["source"])
    project = request["project"]
    if project["robotId"] != "panda":
        raise ValueError("Select a Panda pickPlace project for Studio policies.")
    manifest = load_rig(HERE / "rah/rigs/armature-panda-bench.json")
    profile = benchmark_profile(request, manifest)
    task = {"name": "studio-placement", "instruction": "Place and release.", "scene": {"studioProject": project}}
    session = StudioSession(manifest, task, HERE, headless=True, speed=0, step_mode=False)
    session.profile = profile
    session.record = record and bool(profile)
    session.compact = request.get("compact", False)
    session.tracker_reads = 0
    session.read_limit_hit = False
    session.read_budget = request.get("readBudget", 600)
    with Backend(manifest["backend"]) as backend:
        if __name__ == "__main__" and session.compact:
            # Only the trusted simulator needs the full trial budget. Limit
            # the policy interpreter before it runs any submitted steps.
            resource.setrlimit(resource.RLIMIT_CPU, (15, 16))
        session.backend = backend
        session.rig = Rig(backend, manifest)
        session.rig._begin(task, project.get("seed", 1))
        session.episode = {"context": session._public_context(), "steps": [], "open": {}}
        if session.compact:
            session.episode["context"].pop("seed", None)
        calls = 0

        def dispatch(op, **kwargs):
            nonlocal calls
            calls += 1
            if calls > 600 or len(session.episode["steps"]) >= 80:
                raise ValueError("Policy device or step budget exceeded.")
            return session.call(op, kwargs)

        # Reuse the policy API in this one-shot worker without opening an HTTP server.
        p._call = dispatch
        interpreter = Interpreter(p.connect())
        session.start_trace(interpreter)
        error = None
        failure = None
        try:
            interpreter.block(statements)
        except (EpisodeOver, SystemExit):
            pass
        except Exception as exc:
            error = f"Line {interpreter.line}: {str(exc)[:250]}"
            # Only a failed policy requirement is safe to quote as a development
            # diagnostic. Never forward arbitrary backend exceptions or state.
            if profile and isinstance(exc, p.StepFailed) and session.episode["steps"]:
                failed = session.episode["steps"][-1]
                if failed["status"] == "failed":
                    failure = {"step": failed["name"], "tick": failed["end"]["step"],
                               "line": interpreter.line, "error": str(exc)[:250]}
            if profile and interpreter.lookup_failed:
                # Only a lookup on the latest motion result is attributable.
                # Restricted observations and arbitrary exceptions stay opaque.
                failure = {"step": interpreter.step.name if interpreter.step else None,
                           "line": interpreter.line, "error": "Invalid policy lookup"}
        session.flush_trace()
        report = session.rig._finish()["report"]
        if session.compact:
            result = {"ok": report["success"] and not error, "ticks": report["steps"],
                      "reads": session.tracker_reads, "goalErrorM": report["goal_error_m"],
                      "outcome": "read-limit" if session.read_limit_hit else ("policy-error" if error else report["outcome"])}
            if profile:
                if failure is not None:
                    failure.setdefault("tick", report["steps"])
                studio = report["studio"]
                result.update(stableTicks=studio["stable_ticks"], failure=failure, checksPassed=[
                    bool(item["checks"]) and all(c["pass"] is True for c in item["checks"])
                    for item in studio["results"]])
            if session.record:
                result["frames"] = session.pending
            return result
        steps = [dict(name=s["name"], status=s["status"], tick=s["end"]["step"], start=s["begin"]["step"],
                      checks=s["checks"], error=s["error"])
                 for s in session.episode["steps"]]
        for name in session.episode["open"]:
            steps.append(dict(name=name, status="ended", tick=report["steps"],
                              start=session.episode["open"][name]["begin"]["step"]))
        return {"ok": report["success"] and not error, "error": error, "steps": steps,
                "failureLine": interpreter.line if error else None,
                "seed": project.get("seed", 1), "rig": manifest["name"],
                "objective": report["studio"]["objective"], "outcome": report["outcome"], "ticks": report["steps"], "goalErrorM": report["goal_error_m"],
                "checks": report["studio"]["results"], "failure": report["studio"]["failure"]}


if __name__ == "__main__":
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    try:
        request = json.load(sys.stdin)
        # Node inherits this limit at spawn. A full placement trial can take
        # more than 15 CPU seconds on Linux. The parent enforces 30s wall time.
        limits = (30, 31) if request.get("compact") else (15, 16)
        resource.setrlimit(resource.RLIMIT_CPU, limits)
        print(json.dumps(run(request, record=sys.argv[1:] == ["--record"]), allow_nan=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)[:400]}))
