"""Offline, deterministic feedback from public RAH experiment revisions."""

from . import bench, experiment


_PROBES = {
    "timeout": "Check the worker deadline and per-step waits. No final measurements were returned.",
    "read-limit": "Count tracker reads per part and bound retries within the read budget.",
    "never_grasped": "Check the tracker transform, approach height and jaw opening at contact.",
    "slipped": "Compare holding signals after lift and during transport. Test lower acceleration.",
    "not_released": "Check gripper opening and clearance during withdrawal.",
    "off_target": "Check target coordinates, release height and post-release settling.",
    "disturbed": "Inspect travel clearance over previously placed parts.",
    "fell": "Inspect the last supported pose and transport path for loss of support.",
    "safety_violation": "Inspect the trajectory against motion limits before retrying.",
    "policy-error": "Inspect the recorded policy location and add a named requirement to isolate the failure.",
}


def _probe(outcome, message):
    if outcome == "policy-error":
        if message == "Invalid policy lookup":
            return "Check the return shape of the preceding API call and the field or index accessed."
        if message and "did not hold" in message:
            return "Inspect the action before the failed requirement and its observed postcondition."
    return _PROBES.get(outcome, "Inspect the saved trial measurements.")


def _evidence(root, revision):
    folder = root / revision["directory"]
    score = experiment._load(folder / "score.json")
    policy = (folder / "policy.py").read_bytes()
    if (bench._digest(bench._json(score)) != revision["scoreHash"]
            or bench._digest(policy) != revision["policyHash"]):
        raise ValueError("Revision changed while reading evidence.")
    return score["rows"], policy.decode("ascii").split("\n")


def _signature(row):
    detail = row.get("failure", {})
    return row["outcome"], detail.get("step"), detail.get("error")


def diagnose(root, version=None, against=None):
    history = experiment.history(root)
    revisions = history["revisions"]
    if not revisions:
        raise ValueError("Run a policy before requesting a diagnosis.")
    if version is None:
        version = len(revisions)
    if not 1 <= version <= len(revisions):
        raise ValueError("Select an existing revision.")
    if against is not None and not 1 <= against < version:
        raise ValueError("Comparison requires an earlier revision.")
    if against is None and version > 1:
        against = version - 1

    current = revisions[version - 1]
    rows, lines = _evidence(root, current)
    changes = None
    if against:
        baseline = revisions[against - 1]
        previous, _ = _evidence(root, baseline)
        changes = {"version": against, "passed": baseline["passed"], "gained": [], "lost": [],
                   "sameFailure": [], "changedFailure": []}
        # history() has verified identical seed order and project fingerprints.
        for old, new in zip(previous, rows):
            if old["ok"] != new["ok"]:
                key = "gained" if new["ok"] else "lost"
            elif not new["ok"]:
                key = "sameFailure" if _signature(old) == _signature(new) else "changedFailure"
            else:
                continue
            changes[key].append(new["seed"])

    groups = {}
    for row in rows:
        if row["ok"]:
            continue
        outcome, step, message = _signature(row)
        detail = row.get("failure", {})
        line = detail.get("line")
        if type(line) is not int or not 1 <= line <= len(lines):
            line = None
        key = (outcome, step, message, line)
        if key not in groups:
            groups[key] = {"outcome": outcome, "step": step, "message": message,
                           "line": line, "source": lines[line - 1].strip() if line else None,
                           "nextCheck": _probe(outcome, message), "count": 0, "trials": []}
        group = groups[key]
        group["count"] += 1
        group["trials"].append({"seed": row["seed"], "failureTick": detail.get("tick"),
                                "ticks": row["ticks"], "reads": row["reads"],
                                "goalErrorM": row["goalErrorM"]})

    return {"format": "rah-diagnosis-v1", "task": history["task"], "split": "dev",
            "version": version, "policyHash": current["policyHash"], "scoreHash": current["scoreHash"],
            "passed": current["passed"], "total": current["total"], "comparison": changes,
            "groups": sorted(groups.values(), key=lambda group: -group["count"])}
