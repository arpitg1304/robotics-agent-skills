"""Re-score two saved Codex edits against the unmodified Studio starter."""
import json
from pathlib import Path
import shutil
import sys
import tempfile

from . import bench, experiment, repair_runtime, watch

TASK = "mixed-width-v1"
# Pin the original source so a changed starter cannot silently rewrite the story.
REVISIONS = (
    ("scripts/studio-starter.py", "Studio starter", "91895aa183534ecd17c98284d712d047da24981730fed8daddcd41a9713d5a55"),
    ("benchmarks/repair/retry.py", "Retry the grasp", "f869c573331cb1674047d34b9886eb3586897f99322eeb81e1f2e89598c971bc"),
    ("benchmarks/repair/clearance.py", "Raise the transfer", "d8e6da8e6abd61e493623b549285ca6d0d1e2fb9ee727768c73b7ad019d3413c"),
)


def register(commands):
    demo = commands.add_parser("demo", help="Reproduce a saved agent experiment locally.")
    cmd = demo.add_subparsers(required=True).add_parser("repair", help="Replay two Codex edits on four Panda workcells.")
    runtime = cmd.add_mutually_exclusive_group()
    runtime.add_argument("--armature", type=Path, help="Use an existing built checkout.")
    runtime.add_argument("--setup", action="store_true",
                         help="Download, build and reuse the pinned Armature runtime in the user cache.")
    cmd.add_argument("--out", type=Path, default=Path("runs"), help="Parent directory for verified replay data.")
    cmd.add_argument("--fresh", action="store_true", help="Run all 12 trials again in a new directory.")
    cmd.add_argument("--no-open", action="store_true", help="Print the local viewer link without opening a browser.")
    cmd.add_argument("--check", action="store_true", help="Rerun all trials and print JSON without starting a server.")
    cmd.set_defaults(handler=command)


def check(root, config):
    saved, revisions, _, _ = experiment._read(root)
    if saved != config or [r["policyHash"] for r in revisions] != [r[2] for r in REVISIONS]:
        raise ValueError("Demo inputs changed. Run again with --fresh.")
    for r in revisions:
        for seed in config["seeds"]:
            if not watch._clip(root, r["version"], seed)["frames"]:
                raise ValueError(f"Missing replay for seed {seed}. Run again with --fresh.")
    first, retry, final = revisions
    if first["passed"] or final["passed"] != len(config["seeds"]):
        raise ValueError(f"Starter or final score changed. Inspect the measured trials in {root}.")
    if not retry["gained"] or not final["gained"] or retry["lost"] or final["lost"]:
        raise ValueError(f"Expected two gains without regressions. Inspect the measured trials in {root}.")
    failure = watch._clip(root, 1, retry["gained"][0])["row"].get("failure", {})
    if failure.get("step") != "Grasp":
        raise ValueError("Baseline grasp failure did not reproduce.")
    return {"directory": str(root), "task": TASK, "seeds": config["seeds"],
            "scores": [r["passed"] for r in revisions], "failure": failure}


def prepare(home, parent, fresh):
    for name, _, digest in REVISIONS:
        path = home / name
        if not path.is_file() or bench._digest(path.read_bytes()) != digest:
            raise ValueError(f"Need the matching Armature repair demo checkout. Check {path}.")
    if not (home / "node_modules/esbuild").is_dir() or not shutil.which("node") or not all((home / name).is_file() for name in
            ("dist/armature-experiment.mjs", "dist/robotics-arm-studio.html")):
        raise ValueError(f"Use Node 22+ and run npm ci && npm run build in {home}.")
    parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=parent, prefix=".repair-") as temp:
        stage = Path(temp) / "experiment"
        config = experiment.initialize(stage, TASK, armature=home)
        key = bench._digest(bench._json([config, REVISIONS]))[:12]
        root = parent / ("repair-" + key)
        if root.exists() and not fresh:
            print("Checking saved recordings…", file=sys.stderr)
            return check(root, config)
        print("Mixed-width sorting · 4 public layouts · saved Codex edits · no model call", file=sys.stderr)
        for index, (name, note, _) in enumerate(REVISIONS, 1):
            print(f"  {index}/3  {note}…", end=" ", flush=True, file=sys.stderr)
            result = experiment.run(stage, home / name, note, home)
            print(f"{result['passed']}/{result['total']} passed", file=sys.stderr)
        if root.exists():
            root = parent / ("repair-" + key + "-" + Path(temp).name.split("-")[-1])
        stage.rename(root)
    return check(root, config)


def command(args):
    try:
        home = repair_runtime.install() if args.setup else bench._home(args.armature)
        result = prepare(home, args.out, args.fresh or args.check)
        if args.check:
            print(json.dumps({**result, "armature": str(home)}))
            return 0
        print("Experiment saved in", result["directory"], file=sys.stderr)
        return watch.serve(Path(result["directory"]), home, demo=True, launch=not args.no_open)
    except (ValueError, OSError, KeyError, TypeError) as exc:
        print(f"Cannot start repair demo. {exc}", file=sys.stderr)
        return 2
