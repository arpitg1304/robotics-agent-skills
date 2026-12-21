"""Append-only development experiments for restricted benchmark policies."""

from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile

from . import bench


def _save(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")


def _load(path):
    return json.loads(path.read_bytes())


def initialize(root, task, episodes=None, armature=None):
    home = bench._home(armature)
    spec = bench.describe(task, home)
    seeds = spec["publicSeeds"]
    if episodes is not None and (type(episodes) is not int or not 1 <= episodes <= len(seeds)):
        raise ValueError(f"Choose 1 to {len(seeds)} episodes.")
    config = {"format": "rah-experiment-v1", "spec": spec, "seeds": seeds[:episodes],
              "runtime": bench._provenance(home)}
    root.mkdir(parents=True, mode=0o700)
    _save(root / "experiment.json", config)
    return config


def _revision(folder, version, config, projects, previous):
    """Check a saved or staged revision against the same experiment contract."""
    spec = config["spec"]
    expected = {"format": "rah-bench-v1", "task": spec["id"], "mode": spec["track"],
                "split": "dev", "total": len(config["seeds"]), "budgets": spec["budgets"],
                "specHash": bench._digest(bench._json(spec)), **config["runtime"]}
    record = _load(folder / "revision.json")
    score = _load(folder / "score.json")
    policy = (folder / "policy.py").read_bytes()
    rows = score["rows"]
    hashes = [row["projectHash"] for row in rows]
    passed = {row["seed"] for row in rows if row["ok"]}
    if (record["version"] != version
            or record["configHash"] != bench._digest(bench._json(config))
            or record["scoreHash"] != bench._digest(bench._json(score))
            or score["policyHash"] != bench._digest(policy)
            or any(score[key] != value for key, value in expected.items())
            or [row["seed"] for row in rows] != config["seeds"]
            or len(passed) != score["passed"]
            or (projects is not None and hashes != projects)):
        raise ValueError(f"Inconsistent experiment artifacts in {folder.name}.")
    summary = {**record, "policyHash": score["policyHash"], "passed": len(passed),
                      "total": len(rows), "gained": sorted(passed - previous) if projects else [],
                      "lost": sorted(previous - passed), "directory": f"v{version:04d}"}
    return summary, hashes, passed


def _read(root):
    config = _load(root / "experiment.json")
    if config["format"] != "rah-experiment-v1":
        raise ValueError("Unsupported experiment format.")
    revisions = []
    projects, previous = None, set()
    folders = sorted(root.glob("v[0-9]*"), key=lambda p: int(p.name[1:]))
    for version, folder in enumerate(folders, 1):
        if folder.name != f"v{version:04d}":
            raise ValueError(f"Missing or misnamed revision v{version:04d}.")
        summary, projects, previous = _revision(folder, version, config, projects, previous)
        revisions.append(summary)
    return config, revisions, projects, previous


def history(root):
    config, revisions, _, _ = _read(root)
    return {"task": config["spec"]["id"], "seeds": config["seeds"], "revisions": revisions}


def run(root, policy, note="", armature=None):
    config, revisions, projects, previous = _read(root)
    home = bench._home(armature)
    task = config["spec"]["id"]
    if bench.describe(task, home) != config["spec"] or bench._provenance(home) != config["runtime"]:
        raise ValueError("Benchmark or runtime changed. Restore the original checkout or start a new experiment.")
    version = len(revisions) + 1
    destination = root / f"v{version:04d}"
    # A complete nonempty directory is published in one rename. Concurrent
    # writers cannot replace an existing revision on POSIX.
    with tempfile.TemporaryDirectory(dir=root, prefix=".pending-") as tmp:
        draft = Path(tmp)
        snapshot = draft / "policy.py"
        source = bench._freeze(policy).encode()
        snapshot.write_bytes(source)
        recordings = {}
        score = bench.evaluate(task, snapshot, armature=home, episodes=len(config["seeds"]),
                               recordings=recordings)
        recording_hashes = {}
        for seed, recording in recordings.items():
            data = bench._json(recording)
            (draft / f"seed-{seed}.json").write_bytes(data)
            recording_hashes[str(seed)] = bench._digest(data)
        if score["policyHash"] != bench._digest(source):
            raise ValueError("Policy changed during evaluation.")
        _save(draft / "score.json", score)
        _save(draft / "revision.json", {"version": version, "note": note,
              "recordings": recording_hashes,
              "createdAt": datetime.now(timezone.utc).isoformat(),
              "configHash": bench._digest(bench._json(config)), "scoreHash": bench._digest(bench._json(score))})
        summary, _, _ = _revision(draft, version, config, projects, previous)
        draft.rename(destination)
    return summary


def register(commands):
    parser = commands.add_parser("experiment", help="Track benchmark policy revisions on fixed public scenes.")
    actions = parser.add_subparsers(dest="action", required=True)
    for action, help_text in (("init", "Pin the benchmark and runtime in a new directory."),
                              ("run", "Evaluate and save a new policy revision."),
                              ("history", "Check saved artifacts and compare revisions offline."),
                              ("diagnose", "Group failed trials and compare their evidence offline."),
                              ("improve", "Propose and test bounded policy revisions."),
                              ("verify", "Compare baseline and incumbent on the same private scenes."),
                              ("report", "Read development and paired verification metrics offline."),
                              ("watch", "Watch recorded public trials in Armature.")):
        cmd = actions.add_parser(action, help=help_text)
        cmd.set_defaults(handler=command)
        cmd.add_argument("directory", type=Path)
        if action in ("init", "run", "improve", "watch", "verify"):
            cmd.add_argument("--armature", type=Path)
        if action == "init":
            cmd.add_argument("--task", choices=bench.TASKS, required=True)
            cmd.add_argument("--episodes", type=int, help="Use the first N public scenes (default all).")
        elif action == "report":
            cmd.add_argument("--markdown", action="store_true", help="Print a readable comparison table.")
        elif action == "verify":
            cmd.add_argument("--reference", type=Path, required=True)
            cmd.add_argument("--audit-dir", type=Path, required=True)
            cmd.add_argument("--episodes", type=int, default=20, help="Private scene pairs (1–32).")
        elif action == "improve":
            from .improve import options
            options(cmd)
        elif action == "diagnose":
            cmd.add_argument("--version", type=int, help="Revision to inspect (default latest).")
            cmd.add_argument("--against", type=int, help="Earlier comparison revision (default previous).")
        elif action == "run":
            cmd.add_argument("--policy", type=Path, required=True)
            cmd.add_argument("--note", default="", help="What changed in this revision?")


def command(args):
    try:
        if args.action == "init":
            result = initialize(args.directory, args.task, args.episodes, args.armature)
        elif args.action == "run":
            result = run(args.directory, args.policy, args.note, args.armature)
        elif args.action == "improve":
            from .improve import improve
            result = improve(args)
        elif args.action == "verify":
            from .verification import verify
            result = verify(args.directory, args.reference, args.audit_dir, args.episodes, args.armature)
        elif args.action == "report":
            from .verification import markdown, report
            result = report(args.directory)
            if args.markdown:
                print(markdown(result))
                return 0
        elif args.action == "watch":
            from .watch import serve
            return serve(args.directory, args.armature)
        elif args.action == "diagnose":
            from .diagnostics import diagnose
            result = diagnose(args.directory, args.version, args.against)
        else:
            result = history(args.directory)
        print(json.dumps(result, allow_nan=False))
        return 0
    except (bench.BenchError, ValueError, OSError, KeyError, TypeError) as exc:
        print(json.dumps({"error": str(exc)}))
        return 2
