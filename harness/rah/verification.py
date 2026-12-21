"""Paired evaluation of frozen policies. Only aggregates leave the private audit."""
from collections import Counter
import os
from pathlib import Path
import tempfile

from . import bench, diagnostics, experiment, improve


def _metrics(pairs):
    def summary(index):
        failures = Counter(pair[index]["outcome"] for pair in pairs if not pair[index]["ok"])
        passed = len(pairs) - sum(failures.values())
        return {"passed": passed, "successRate": passed / len(pairs), "failures": dict(failures)}

    counts = Counter((a["ok"], b["ok"]) for a, b in pairs)
    gained, lost = counts[False, True], counts[True, False]
    return {"total": len(pairs), "baseline": summary(0), "selected": summary(1),
            "gained": gained, "lost": lost, "bothPassed": counts[True, True],
            "bothFailed": counts[False, False], "delta": (gained - lost) / len(pairs)}


def _snapshot(root):
    config, revisions, _, _ = experiment._read(root)
    if not revisions:
        raise ValueError("Run a baseline policy first with experiment run.")
    selected, _ = improve.select(root, revisions)
    baseline = revisions[0]
    rows = [diagnostics._evidence(root, rev)[0] for rev in (baseline, selected)]
    manifest = {"format": "rah-comparison-v1", "task": config["spec"]["id"],
                "configHash": bench._digest(bench._json(config)),
                "historyHash": bench._digest(bench._json([r["scoreHash"] for r in revisions])),
                "revisionCount": len(revisions), "baseline": baseline["version"],
                "selected": selected["version"], "baselineHash": baseline["policyHash"],
                "selectedHash": selected["policyHash"], "dev": _metrics(list(zip(*rows)))}
    return config, manifest, (baseline, selected)


def _path(root, manifest):
    return root / f"verification-v{manifest['revisionCount']:04d}.json"


def report(root):
    """A score only applies to the exact development history that was verified."""
    _, manifest, _ = _snapshot(root)
    path = _path(root, manifest)
    if not path.exists():
        return {**manifest, "heldOut": None}
    saved = experiment._load(path)
    result = saved["report"]
    if (bench._digest(bench._json(result)) != saved["digest"]
            or any(result[k] != v for k, v in manifest.items())):
        raise ValueError("Verification report changed or belongs to different revisions.")
    return result


def verify(root, reference, audit_dir, episodes=20, armature=None):
    if os.name != "posix" or type(episodes) is not int or not 1 <= episodes <= 32:
        raise ValueError("Choose 1–32 private scenes on macOS or Linux.")
    root, audit = Path(root).resolve(), Path(audit_dir).resolve()
    if audit.is_relative_to(root) or Path(reference).resolve().is_relative_to(root):
        raise ValueError("Keep the private audit and trusted reference outside the experiment.")
    config, manifest, revisions = _snapshot(root)
    if manifest["revisionCount"] < 2:
        raise ValueError("Run a second revision before paired verification.")
    path = _path(root, manifest)
    if path.exists():
        raise ValueError("Already verified this history. Use experiment report.")
    home = bench._home(armature)
    spec = config["spec"]

    def check_runtime():
        if (bench.describe(spec["id"], home) != spec
                or bench._provenance(home) != config["runtime"]):
            raise ValueError("Runtime changed. Re-run the policies in a fresh experiment.")

    check_runtime()
    sources = [bench._freeze(root / rev["directory"] / "policy.py") for rev in revisions]
    if any(bench._digest(s.encode()) != rev["policyHash"] for s, rev in zip(sources, revisions)):
        raise ValueError("Policy changed before verification.")
    trusted = bench._freeze(reference)
    reference_hash = bench._digest(trusted.encode())
    if reference_hash in {manifest["baselineHash"], manifest["selectedHash"]}:
        raise ValueError("Use a separate trusted reference for screening.")
    try:
        audit.mkdir(mode=0o700, parents=True)
        experiment._save(audit / "manifest.json", {**manifest, "runtime": config["runtime"],
                         "referenceHash": reference_hash, "episodes": episodes})
        projects = bench._screen(home, spec["id"], trusted, episodes, spec["publicSeeds"], audit)
        pairs = []
        for project in projects:
            before, after = [bench._trial(home, project, source) for source in sources]
            pairs.append((before, after))
            experiment._save(audit / f"pair-{len(pairs)}.json",
                             {"seed": project["seed"], "projectHash": bench._digest(bench._json(project)),
                              "baseline": before, "selected": after})
        check_runtime()
        if _snapshot(root)[1] != manifest:
            raise ValueError("Experiment changed during verification. No score issued.")
        held = _metrics(pairs)
        result = {**manifest, "referenceHash": reference_hash, "heldOut": held,
                  "generalizationGap": manifest["dev"]["selected"]["successRate"]
                  - held["selected"]["successRate"]}
        experiment._save(audit / "report.json", result)
        # Publish once, without overwriting another verifier's result.
        with tempfile.TemporaryDirectory(dir=root) as temp:
            draft = Path(temp) / "aggregate.json"
            experiment._save(draft, {"report": result, "digest": bench._digest(bench._json(result))})
            os.link(draft, path)
    except OSError:
        raise bench.BenchError("Cannot create a new private audit or publish verification.") from None
    return result


def markdown(result):
    """Render the aggregate comparison without access to the verifier."""
    lines = [f"## {result['task']} · v{result['baseline']:04d} → v{result['selected']:04d}", "",
             "| Scenes | Baseline | Selected | Gained | Lost | Change |",
             "| --- | --- | --- | --- | --- | --- |"]
    details = []
    for key, label in (("dev", "Development"), ("heldOut", "Held out")):
        metrics = result[key]
        if metrics is None:
            details.append("No held-out result for this revision history.")
            continue
        total = metrics["total"]
        lines.append(f"| {label} | {metrics['baseline']['passed']}/{total} | "
                     f"{metrics['selected']['passed']}/{total} | {metrics['gained']} | "
                     f"{metrics['lost']} | {100 * metrics['delta']:+.1f} pp |")
        for role in ("baseline", "selected"):
            counts = metrics[role]["failures"]
            if counts:
                failures = ", ".join(f"{k} ({counts[k]})" for k in sorted(counts))
                details.append(f"- {label} · {role} failures — {failures}")
    if result["heldOut"]:
        details.extend(["", f"Selected policy gap (development minus held out) "
                        f"**{100 * result['generalizationGap']:+.1f} pp**.",
                        "Held-out scenes were screened by a reference policy."])
    return "\n".join([*lines, "", *details])
