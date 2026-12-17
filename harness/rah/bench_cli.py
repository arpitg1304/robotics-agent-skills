"""JSON CLI for versioned Armature challenges."""

import json
from pathlib import Path


def register(commands):
    parser = commands.add_parser("bench", help="Discover, develop and score Armature benchmark policies.")
    actions = parser.add_subparsers(dest="action", required=True)
    for action, description in (
        ("list", "List supported benchmark IDs."),
        ("describe", "Print the public task specification."),
        ("run", "Score a policy on public development scenes."),
        ("verify", "Operator only. Score a frozen policy on fresh, reference-screened scenes."),
    ):
        cmd = actions.add_parser(action, help=description, description=description)
        cmd.set_defaults(handler=command)
        if action == "list":
            continue
        cmd.add_argument("task", help="Task ID from rah bench list.")
        cmd.add_argument("--armature", type=Path, help="Armature checkout (defaults to ARMATURE_HOME).")
        if action == "describe":
            continue
        cmd.add_argument("--mode", choices=["tracker"], default="tracker")
        cmd.add_argument("--policy", type=Path, required=True, help="Restricted Studio Python policy.")
        cmd.add_argument("--episodes", type=int, help="Number of episodes (default 4).")
        if action == "verify":
            cmd.add_argument("--reference", type=Path, required=True,
                             help="Trusted operator policy for checking scene feasibility.")
            cmd.add_argument("--audit-dir", type=Path, required=True,
                             help="New private directory outside the submitting agent's workspace.")


def command(args):
    from . import bench

    try:
        if args.action == "list":
            result = {"tasks": list(bench.TASKS)}
        elif args.action == "describe":
            result = bench.describe(args.task, armature=args.armature)
        else:
            result = bench.evaluate(
                args.task, args.policy, mode=args.mode, armature=args.armature, episodes=args.episodes,
                verify=args.action == "verify", reference=getattr(args, "reference", None),
                audit_dir=getattr(args, "audit_dir", None),
            )
        print(json.dumps(result, allow_nan=False))
        # A zero score is a valid evaluation. Automation should read passed and total.
        return 0
    except (bench.BenchError, OSError, ValueError) as exc:
        print(json.dumps({"error": str(exc)}))
        return 2
