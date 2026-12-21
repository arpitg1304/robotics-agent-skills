"""Local tracker benchmark for a trusted operator and a restricted Studio submission.

The operator owns the simulator, worker, reference policy and private audit tree.
The submitted program is data for the one-shot Studio interpreter. An agent with
shell access to this machine is outside this trust model.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys

from robot_env_protocol.adapters import ADAPTERS_DIR

from .backend import BackendError, PACKAGE_DIR, resolve_armature_home

TASKS = ("mixed-width-v1", "shifted-blocks-v1")
_BUDGETS = {"ticks": 3600, "readBudget": 8, "timeoutSeconds": 30, "resets": 0}


class BenchError(ValueError):
    """Invalid submission, configuration or verifier failure. No score is valid."""


def _home(armature):
    try:
        return Path(armature).expanduser().resolve() if armature else resolve_armature_home()
    except BackendError as exc:
        raise BenchError("Select a built Armature checkout with --armature.") from exc


def describe(task, armature=None):
    if task not in TASKS:
        raise BenchError("Unknown benchmark. Available: " + ", ".join(TASKS))
    try:
        spec = json.loads((_home(armature) / "benchmarks" / (task + ".json")).read_bytes())
    except (OSError, ValueError):
        raise BenchError("Cannot load the benchmark spec. Check the Armature version.") from None
    expected = {"id": task, "version": 1, "track": "tracker", "robotId": "panda",
                "engine": "cannon", "physicsMode": "kinematic", "contactModel": "legacy",
                "objective": "placement-v1", "budgets": _BUDGETS, "publicSeeds": [42, 43, 44, 45]}
    if (not isinstance(spec, dict) or any(spec.get(k) != v for k, v in expected.items())
            or not isinstance(spec.get("scoring"), dict) or spec["scoring"].get("toleranceMm") != 18
            or spec["scoring"].get("holdTicks") != 15):
        raise BenchError("Incompatible benchmark spec.")
    return spec


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def _json(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _provenance(home):
    # The Node generator loads the built runner. The bridge bundles live source.
    def tree_hash(root, paths):
        return _digest(_json({p.relative_to(root).as_posix(): _digest(p.read_bytes()) for p in paths}))

    try:
        paths = [home / "package-lock.json"]
        for directory, mask in (("src", "*.js"), ("vendor", "*.js"), ("assets", "*.b64")):
            paths.extend((home / directory).rglob(mask))
        return {
            "generatorHash": _digest((home / "benchmarks/generate.mjs").read_bytes()),
            "runnerHash": _digest((home / "dist/armature-experiment.mjs").read_bytes()),
            "simulatorHash": tree_hash(home, paths),
            "bridgeHash": _digest((ADAPTERS_DIR / "armature/bridge.mjs").read_bytes()),
            "workerHash": tree_hash(PACKAGE_DIR, PACKAGE_DIR.rglob("*.py")),
            "rigHash": _digest((PACKAGE_DIR / "rigs/armature-panda-bench.json").read_bytes()),
        }
    except OSError:
        raise BenchError("Cannot fingerprint runtime. Check the installation and run npm run build in Armature.") from None


def _freeze(path):
    from .studio_policy import parse
    try:
        with Path(path).open("rb") as file:
            source = file.read(16385).decode("ascii")
        parse(source)
        return source
    except OSError:
        raise BenchError("Cannot read the requested policy file.") from None
    except (SyntaxError, ValueError, RecursionError) as exc:
        raise BenchError("Invalid Studio policy: " + str(exc)) from None


def _invoke(command, home, payload=None):
    """Kill the worker and its Node bridge together on timeout or interruption."""
    env = {"PATH": os.environ.get("PATH", os.defpath), "ARMATURE_HOME": str(home)}
    try:
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, cwd=home, env=env, start_new_session=True) as child:
            try:
                stdout, _ = child.communicate(payload, timeout=_BUDGETS["timeoutSeconds"])
            except BaseException:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                raise
    except OSError:
        raise BenchError("Cannot launch benchmark worker. Check the Python and Node installations.") from None
    if child.returncode:
        raise BenchError("Benchmark worker exited unexpectedly. Check the Armature build.")
    try:
        value = json.loads(stdout)
    except (ValueError, RecursionError):
        raise BenchError("Invalid benchmark worker response.") from None
    if not isinstance(value, dict):
        raise BenchError("Expected a benchmark object.")
    return value


def _generate(home, task, seed):
    try:
        project = _invoke(["node", "benchmarks/generate.mjs", task, "--seed", str(seed)], home)
    except subprocess.TimeoutExpired:
        raise BenchError("Workcell generation timed out.") from None
    # Keep the number and identity of scored goals tied to the generated scene.
    try:
        blocks = project["task"]["blocks"]
        releases = [s for s in project["task"]["stages"] if s["kind"] == "release"]
        parts = {e["id"] for e in project["entities"] if e["role"] == "part"}
        zones = {e["id"] for e in project["entities"] if e["role"] == "zone"}
        valid = (
            project["seed"] == seed and project["robotId"] == "panda" and project["physicsMode"] == "kinematic"
            and 2 <= len(parts) == len(zones) == len(blocks) == len(releases) <= 5
            and len(project["entities"]) == 2 * len(parts)
            and all(b["kind"] == "pickPlace" for b in blocks)
            and {b["object"] for b in blocks} == parts and {b["target"] for b in blocks} == zones
            and {(b["id"], b["object"], b["target"]) for b in blocks}
            == {(s["blockId"], s["object"], s["target"]) for s in releases if s["tolerance"] == 0.018}
        )
    except (KeyError, TypeError):
        valid = False
    if not valid:
        raise BenchError("Generator returned an incompatible workcell.")
    return project


def _passes(result, errors, ticks):
    stable, goals = result.get("stableTicks"), result.get("checksPassed")
    return (type(stable) is int and 15 <= stable <= ticks and max(errors) <= 0.018
            and isinstance(goals, list) and len(goals) == len(errors) and all(g is True for g in goals))


def _trial(home, project, source, recordings=None):
    request = {"mode": "tracker", "project": project, "source": source,
               "compact": True, "readBudget": _BUDGETS["readBudget"]}
    try:
        command = [sys.executable, "-I", str(PACKAGE_DIR / "studio_policy.py")]
        if recordings is not None:
            command.append("--record")
        result = _invoke(command, home, _json(request))
    except subprocess.TimeoutExpired:
        return {"ok": False, "outcome": "timeout", "ticks": None, "reads": None, "goalErrorM": []}
    if str(result.get("error", "")).startswith("Backend exited during"):
        raise BenchError("Simulator exited before returning a placement verdict. No score issued.")
    # Only a measured placement-v1 verdict from the worker can earn a pass.
    ok, outcome = result.get("ok"), result.get("outcome")
    ticks, reads, errors = result.get("ticks"), result.get("reads"), result.get("goalErrorM")
    outcomes = ("success", "safety_violation", "disturbed", "fell", "never_grasped",
                "slipped", "not_released", "off_target", "read-limit", "policy-error")
    if (outcome not in outcomes or ok is not (outcome == "success")
            or type(ticks) is not int or not 0 <= ticks <= _BUDGETS["ticks"]
            or type(reads) is not int or not 0 <= reads <= _BUDGETS["readBudget"]
            or not isinstance(errors, list) or len(errors) != len(project["task"]["blocks"])
            or not all(type(v) in (int, float) and 0 <= v < math.inf for v in errors)
            or (outcome == "read-limit" and reads != _BUDGETS["readBudget"])
            or (ok and (result.get("error") or result.get("failure") or not _passes(result, errors, ticks)))):
        raise BenchError("Missing or inconsistent Studio placement verdict. No score issued.")
    row = {"ok": ok, "outcome": outcome, "ticks": ticks, "reads": reads, "goalErrorM": errors}
    failure = result.get("failure")
    if not ok and isinstance(failure, dict):
        row["failure"] = {key: failure.get(key) for key in ("step", "tick", "line", "error")}
    if recordings is not None and "frames" in result:
        recordings[project["seed"]] = {"project": project, "frames": result["frames"]}
    return row


def _screen(home, task, reference, count, public, audit):
    """Choose the entire private set before running any submission trials."""
    seen, accepted = set(public), []
    for i in range(4 * count):
        seed = secrets.randbits(32)
        if seed in seen:
            continue
        seen.add(seed)
        project = _generate(home, task, seed)
        verdict = _trial(home, project, reference)
        (audit / f"candidate-{i}.json").write_bytes(_json({"project": project, "reference": verdict}))
        if verdict["outcome"] in ("timeout", "read-limit"):
            raise BenchError("Reference exceeded its budget. No score issued.")
        if verdict["ok"]:
            accepted.append(project)
            if len(accepted) == count:
                return accepted
    raise BenchError("Could not fill the private set with reference passes. No score issued.")


def evaluate(task, policy, *, verify=False, episodes=None, mode="tracker", armature=None,
             reference=None, audit_dir=None, recordings=None):
    """Score one frozen restricted program. Verification returns aggregate counts only."""
    if os.name != "posix" or mode != "tracker":
        raise BenchError("This version supports tracker trials on macOS and Linux.")
    home = _home(armature)
    spec = describe(task, home)
    public = spec["publicSeeds"]
    total = len(public) if episodes is None else episodes
    cap = 32 if verify else len(public)
    if type(total) is not int or not 1 <= total <= cap:
        raise BenchError(f"Choose 1 to {cap} episodes.")
    if verify and recordings is not None:
        raise BenchError("Recording is only available on public scenes.")
    if verify and (not reference or not audit_dir):
        raise BenchError("Verification requires a trusted reference and a new private audit directory.")
    if not verify and (reference is not None or audit_dir is not None):
        raise BenchError("Reference and audit directory are only used for verification.")

    source = _freeze(policy)
    runtime = _provenance(home)
    manifest = {"format": "rah-bench-v1", "task": task, "mode": mode, "split": "verify" if verify else "dev",
                "budgets": spec["budgets"], "policyHash": _digest(source.encode()),
                "specHash": _digest(_json(spec)), **runtime, "total": total}
    if verify:
        try:
            trusted = _freeze(reference)
        except BenchError:
            raise BenchError("Cannot load the trusted Studio reference.") from None
        audit = Path(audit_dir)
        try:
            audit.mkdir(mode=0o700, parents=True)
            (audit / "manifest.json").write_bytes(_json({**manifest, "referenceHash": _digest(trusted.encode())}))
            projects = _screen(home, task, trusted, total, public, audit)
        except OSError:
            raise BenchError("Cannot create private audit. Choose a new writable directory.") from None
    else:
        projects = [_generate(home, task, seed) for seed in public[:total]]

    rows = [{"seed": project["seed"], "projectHash": _digest(_json(project)), **_trial(home, project, source, recordings)}
            for project in projects]
    if runtime != _provenance(home) or spec != describe(task, home):
        raise BenchError("Runtime or benchmark changed during evaluation. No score issued.")
    passed = sum(row["ok"] for row in rows)
    score = {**manifest, "passed": passed, "successRate": passed / total,
             "timeouts": sum(row["outcome"] == "timeout" for row in rows),
             "policyErrors": sum(row["outcome"] == "policy-error" for row in rows),
             "readLimitFailures": sum(row["outcome"] == "read-limit" for row in rows)}
    if verify:
        try:
            (audit / "private.json").write_bytes(_json({**score, "rows": rows}))
        except OSError:
            raise BenchError("Cannot save the private audit. No score issued.") from None
    else:
        score["rows"] = rows
    return score
