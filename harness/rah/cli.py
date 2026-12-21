"""Command line for the robotics agent harness."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

from robot_env_protocol.adapters import setup_armature, setup_mujoco

from . import __version__
from .backend import DEFAULT_ARMATURE_HOME, Backend, BackendError
from .replay import serve
from .rig import Rig, builtin, load_rig, load_task, resolve
from .runner import format_summary, is_policy_program, run

APP_TEMPLATE = '''"""Application for rig '{rig}', task '{task}'.

Task: {instruction}

Run `rah probe --rig {rig_ref}` to see the devices, then iterate with
`rah run --rig {rig_ref} --task {task_ref} --app app.py`.
"""


def run(rig):
    # rig.devices  - device descriptors (units, frames, limits, rates, services)
    # rig.task     - instruction and public cell layout for this episode
    # rig.read(device) / rig.write(device, **command) / rig.call(device, method, **params)
    # rig.step(n)  - advance n control ticks;  rig.mark(label) - name the current phase
    # rig.task["layout"] - goal relations, targets, parts, clearance_height_m, home_tcp
    #
    # Success is judged with every goal relation holding, the gripper open and the parts at
    # rest, and the episode ends the moment that is true. After the last action, keep calling
    # rig.step() until rig.done (or EpisodeOver is raised); returning early is a failure.
    raise NotImplementedError("Write the application.")
'''


POLICY_TEMPLATE = '''"""Policy for rig '{rig}', task '{task}'.

Task: {instruction}

    rah probe --rig {rig_ref}                                   # the devices
    rah run policy.py --rig {rig_ref} --task {task_ref}         # dev seeds, fast
    rah live policy.py --rig {rig_ref} --task {task_ref}        # watch it, step by step
    rah verify policy.py --rig {rig_ref} --task {task_ref}      # held-out seeds, once
"""

from rah import policy as p


def main(ctx):
    # ctx.layout   goal relations, targets, parts, clearance_height_m, home_tcp
    # ctx.devices  descriptors: units, limits, gripper open/closed, cameras or tracker
    #
    # Write the policy as named steps. Each step says what it expects and checks it:
    #
    #     with p.step("locate object_0") as s:
    #         ...
    #         s.check("found", found)
    #
    # Perception: p.look("overhead") on camera rigs, p.read("tracker") on bench rigs.
    # Motion:     p.move_to([x, y, z]), p.gripper(opening), p.close_until_contact().
    with p.step("first look") as s:
        s.result["layout"] = ctx.layout
        s.result["state"] = p.state()
    raise NotImplementedError("Write the policy.")


p.run(main)   # runs main(ctx), then keeps stepping until the episode ends
'''


LESSONS_TEMPLATE = """# Lessons: {rig}

Durable facts learned about this rig while building applications. Read before starting a
task; add to it when a run teaches you something the device descriptors did not say.
"""


def _reference(kind: str, ref: str) -> str:
    """How to refer to a manifest in generated instructions: its name if built in, else its path."""
    path = Path(ref)
    return ref if not path.is_file() and resolve(kind, ref) else str(path.resolve())


def cmd_list(args) -> int:
    print("Built-in rigs:  " + ", ".join(builtin("rigs")))
    print("Built-in tasks: " + ", ".join(builtin("tasks")))
    return 0


def cmd_show(args) -> int:
    """Print a rig or task manifest, so built-in ones can be read without finding the package."""
    manifest = load_rig(args.ref) if args.kind == "rig" else load_task(args.ref)
    print(json.dumps(manifest, indent=2))
    return 0


def cmd_setup(args) -> int:
    """Install a simulator backend (through robot-env-protocol's adapters)."""
    try:
        if args.backend == "mujoco":
            if args.dir or args.no_build:
                print("error: --dir and --no-build apply to armature. MuJoCo installs under ~/.cache/robot-harness; "
                      "point RAH_MUJOCO_PYTHON and MENAGERIE_HOME at an install elsewhere.", file=sys.stderr)
                return 2
            setup_mujoco(update=args.update)
            print("Done. Check it with `rah doctor`.")
            return 0
        target = setup_armature(Path(args.dir) if args.dir else None, update=args.update, build=not args.no_build)
    except BackendError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    if args.dir and target != DEFAULT_ARMATURE_HOME:
        print(f"Done. Set ARMATURE_HOME={target} so rah can find it.")
    else:
        print("Done. Check it with `rah doctor`.")
    return 0


def cmd_conformance(args) -> int:
    """Check a rig's backend against the protocol specification (robot-env-protocol)."""
    from robot_env_protocol.conformance import format_results, run as run_conformance

    results = run_conformance(load_rig(args.rig), args.seed)
    print(format_results(results))
    return 1 if any(r.status == "FAIL" for r in results) else 0


def cmd_doctor(args) -> int:
    ok = True
    node = shutil.which("node")
    print(f"node: {node or 'MISSING (need Node.js 22+)'}")
    ok &= bool(node)
    try:
        with Backend({"type": "armature", "home": args.armature}) as backend:
            info = backend.info
        print(f"armature: {info['home']} (v{info['version']}), robots: {', '.join(info['robots'])}")
    except BackendError as error:
        print(f"armature: {error}")
        ok = False
    try:
        with Backend({"type": "mujoco"}) as backend:
            info = backend.info
        print(f"mujoco: {info['version']}, menagerie {info['home']}, robots: {', '.join(info['robots'])}")
    except BackendError as error:
        print(f"mujoco (optional): {error}")
    return 0 if ok else 1


def cmd_probe(args) -> int:
    manifest = load_rig(args.rig)
    with Backend(manifest["backend"]) as backend:
        rig = Rig(backend, manifest)
        print(json.dumps({"rig": rig.name, "backend": backend.info, "devices": rig.devices}, indent=2))
    return 0


def cmd_init(args) -> int:
    manifest, task = load_rig(args.rig), load_task(args.task)
    workspace = Path(args.workspace)
    app = workspace / ("app.py" if args.app else "policy.py")
    template = APP_TEMPLATE if args.app else POLICY_TEMPLATE
    if app.exists():
        print(f"{app} already exists; not overwriting.", file=sys.stderr)
        return 1
    workspace.mkdir(parents=True, exist_ok=True)
    lessons = workspace / "LESSONS.md"
    if not lessons.exists():
        lessons.write_text(LESSONS_TEMPLATE.format(rig=manifest["name"]), encoding="utf-8")
    app.write_text(
        template.format(
            rig=manifest["name"],
            task=task["name"],
            instruction=task["instruction"],
            rig_ref=_reference("rigs", args.rig),
            task_ref=_reference("tasks", args.task),
        ),
        encoding="utf-8",
    )
    print(f"Created {app}")
    return 0


def cmd_run(args) -> int:
    manifest, task = load_rig(args.rig), load_task(args.task)
    split = args.split
    seeds = args.seeds or task.get("seeds", {}).get(split)
    if not seeds:
        print(f"error: task '{task['name']}' has no {split} seeds; pass --seeds.", file=sys.stderr)
        return 2
    program = args.program or args.app
    if not program:
        print("error: give the program to run, e.g. `rah run policy.py --rig ... --task ...`.", file=sys.stderr)
        return 2
    if not Path(program).is_file():
        print(f"error: {program} not found.", file=sys.stderr)
        return 2
    stamp = f"{time.strftime('%Y%m%d-%H%M%S')}-{task['name']}-{split}"
    out_dir = Path(args.out) if args.out else Path("runs") / stamp
    if is_policy_program(program):
        from .live.session import run_policy

        summary = run_policy(
            manifest, task, program, seeds, out_dir, headless=True, speed=0, step_mode=False,
            timeout_s=args.timeout, split=split, note=args.note, keep_open=False,
            keyframes=args.keyframes, frames=6 if args.frames else 0, jobs=args.jobs, blind=args.blind,
            inspection=args.inspect,
        )
    elif args.inspect:
        raise BackendError("--inspect requires a rah.policy program.")
    elif args.blind:
        print("error: --blind applies to policies (programs using rah.policy).", file=sys.stderr)
        return 2
    else:
        summary = run(manifest, task, program, seeds, out_dir, args.timeout, split, args.note)
    print(format_summary(summary))
    print(f"report: {out_dir / 'report.json'}")
    for line in next_steps(summary, program, manifest, args, out_dir, policy=is_policy_program(program)):
        print(f"next: {line}")
    return 0 if summary["succeeded"] == len(seeds) else 1


def next_steps(summary: dict, program: str, manifest: dict, args, out_dir: Path, policy: bool) -> list[str]:
    """What to do after a run, with the real paths filled in."""
    rig_task = f"--rig {args.rig} --task {args.task}"
    failed = [e for e in summary["episodes"] if not e["success"]]
    watchable = manifest["backend"].get("type") == "armature"
    if failed:
        first = failed[0]
        lines = []
        if policy:
            where = f" (first failed step: '{first['first_failed_step']}')" if first.get("first_failed_step") else ""
            records = out_dir / f"episode-{first['seed']}" / "steps.jsonl"
            lines.append(f"read seed {first['seed']}'s step records{where}: {records}")
            if watchable:
                lines.append(f"watch it: rah live {program} {rig_task} --seeds {first['seed']} --step")
            else:
                lines.append(f"see it: rah run {program} {rig_task} --seeds {first['seed']} --keyframes  (camera images per step)")
        return lines
    if summary.get("task") == "studio-placement":
        return [f"watch it: rah live {program} {rig_task} --seeds {summary['episodes'][0]['seed']}"] if policy else []
    if summary.get("split") == "dev":
        return [f"once you stop changing the policy: rah verify {program} {rig_task}"]
    return []


def cmd_inspect(args) -> int:
    from .live.inspection_io import build_viewer
    path = build_viewer(args.run, args.seed, args.armature)
    print(f"Evaluator replay: {path}")
    return 0


def cmd_live(args) -> int:
    from .live.session import run_policy

    manifest, task = load_rig(args.rig), load_task(args.task)
    seeds = args.seeds or task.get("seeds", {}).get(args.split)
    if not seeds:
        print(f"error: task '{task['name']}' has no {args.split} seeds; pass --seeds.", file=sys.stderr)
        return 2
    stamp = f"{time.strftime('%Y%m%d-%H%M%S')}-{task['name']}-{args.split}-live"
    out_dir = Path(args.out) if args.out else Path("runs") / stamp
    summary = run_policy(
        manifest, task, args.policy, seeds, out_dir, headless=args.headless, speed=args.speed,
        step_mode=args.step, timeout_s=args.timeout, split=args.split, note=args.note,
        keep_open=not args.close, record=Path(args.record) if args.record else None,
        frames=6 if args.frames else 0, inspection=args.inspect,
    )
    print(format_summary(summary))
    print(f"report: {out_dir / 'report.json'}")
    return 0 if summary["succeeded"] == len(seeds) else 1


def cmd_export(args) -> int:
    from .export import export

    page = export(Path(args.run), Path(args.out), args.seed, args.title)
    print(f"Replay page: {page}")
    print("Open it through a web server, e.g. `python3 -m http.server --directory " + str(Path(args.out)) + "`.")
    return 0


def cmd_replay(args) -> int:
    serve(Path(args.run), args.seed, args.armature, args.port, not args.no_open)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rah", description="robot-harness: an agent writes a robot program, runs it in simulation, and reads every step.")
    parser.add_argument("--version", action="version", version=f"robot-harness {__version__}")
    commands = parser.add_subparsers(dest="command", required=True)

    from .author import register as register_author
    from .experiment import register as register_experiment
    from .demo import register as register_demo
    from .bench_cli import register as register_bench
    from .demonstration import register as register_derive
    register_author(commands)
    register_experiment(commands)
    register_demo(commands)
    register_bench(commands)
    register_derive(commands)

    setup = commands.add_parser("setup", help="Install a simulator backend: armature, or mujoco.")
    setup.add_argument("backend", choices=["armature", "mujoco"])
    setup.add_argument("--dir", help=f"Install location (default: {DEFAULT_ARMATURE_HOME}).")
    setup.add_argument("--update", action="store_true", help="Pull the latest version if already installed.")
    setup.add_argument("--no-build", action="store_true", help="Skip building the studio page used by `rah replay`.")
    setup.set_defaults(handler=cmd_setup)

    lister = commands.add_parser("list", help="List the built-in rigs and tasks.")
    lister.set_defaults(handler=cmd_list)

    show = commands.add_parser("show", help="Print a rig or task manifest as JSON.")
    show.add_argument("kind", choices=["rig", "task"])
    show.add_argument("ref", help="Manifest file, or a built-in name (see `rah list`).")
    show.set_defaults(handler=cmd_show)

    doctor = commands.add_parser("doctor", help="Check that the simulator backend is usable.")
    doctor.add_argument("--armature", help="Path to an ARMATURE checkout (default: $ARMATURE_HOME).")
    doctor.set_defaults(handler=cmd_doctor)

    conformance = commands.add_parser(
        "conformance", help="Check a rig's backend against the robot-env-protocol specification.")
    conformance.add_argument("--rig", required=True, help="Rig file or built-in name.")
    conformance.add_argument("--seed", type=int, default=3)
    conformance.set_defaults(handler=cmd_conformance)

    probe = commands.add_parser("probe", help="Print the device descriptors of a rig.")
    probe.add_argument("--rig", required=True, help="Rig file, or a built-in rig name (see `rah list`).")
    probe.set_defaults(handler=cmd_probe)

    init = commands.add_parser("init", help="Create a policy skeleton (policy.py) in a workspace directory.")
    init.add_argument("workspace")
    init.add_argument("--rig", required=True)
    init.add_argument("--task", required=True)
    init.add_argument("--app", action="store_true", help="Write an older-style app.py defining run(rig) instead.")
    init.set_defaults(handler=cmd_init)

    for name, split, text in (
        ("run", "dev", "Run a program on the task's dev seeds, fast and without a window. Iterate against this."),
        ("verify", "held_out", "Acceptance run on the task's held-out seeds. Do not tune against it."),
    ):
        runner = commands.add_parser(name, help=text)
        runner.add_argument("program", nargs="?",
                            help="The program: a policy (uses rah.policy) or an app defining run(rig).")
        runner.add_argument("--rig", required=True)
        runner.add_argument("--task", required=True)
        runner.add_argument("--app", help="Same as the positional program (the older spelling).")
        runner.add_argument("--jobs", type=int, default=4,
                            help="Policies: episodes to run side by side (default 4).")
        runner.add_argument("--keyframes", action="store_true",
                            help="Policies on camera rigs: save a camera image before and after every step.")
        runner.add_argument("--inspect", action="store_true",
                            help="Save evaluator-only MuJoCo states in the sibling .sealed directory.")
        runner.add_argument("--frames", action="store_true",
                            help="Policies: save frames of the 3D scene, for `rah export`.")
        runner.add_argument("--note", default="", help="What this attempt changes; recorded in the ledger.")
        runner.add_argument("--blind", action="store_true",
                            help="Policies: report only what a real cell would (success, steps, last step, "
                                 "errors, the program's own logs); seal ground truth in runs/.sealed/.")
        runner.add_argument("--out", help="Output directory (default: runs/<timestamp>-<task>-<split>).")
        runner.add_argument("--timeout", type=float, default=120, help="Wall-clock seconds per episode; 0 disables.")
        if name == "run":
            runner.add_argument("--seeds", type=int, nargs="+", help="Override the task's dev seeds.")
        runner.set_defaults(handler=cmd_run, split=split, seeds=None)

    live = commands.add_parser(
        "live", help="Watch a policy run: the ARMATURE studio with every step, its checks and keyframes.")
    live.add_argument("policy", help="Python program using rah.policy (named steps, primitives).")
    live.add_argument("--rig", required=True, help="Rig file or built-in name; camera rigs end in -cameras.")
    live.add_argument("--task", required=True)
    live.add_argument("--split", choices=["dev", "held_out"], default="dev", help="Which task seeds to run.")
    live.add_argument("--seeds", type=int, nargs="+", help="Override the seeds.")
    live.add_argument("--headless", action="store_true", help="No window: for batch runs and CI.")
    live.add_argument("--speed", type=float, default=1.0, help="Playback speed in the page; 0 = as fast as possible.")
    live.add_argument("--step", action="store_true", help="Start paused: advance one policy step at a time from the page.")
    live.add_argument("--timeout", type=float, default=300, help="Wall-clock seconds per episode; 0 disables.")
    live.add_argument("--note", default="", help="What this attempt changes; recorded in the ledger.")
    live.add_argument("--out", help="Output directory (default: runs/<timestamp>-<task>-<split>-live).")
    live.add_argument("--close", action="store_true", help="Close the window when the run ends.")
    live.add_argument("--record", metavar="DIR", help="Save screenshots of the live page to DIR (numbered PNGs).")
    live.add_argument("--frames", action="store_true",
                      help="Also save frames of the 3D scene, so `rah export` can make a replay page that animates.")
    live.add_argument("--inspect", action="store_true", help="Save evaluator-only native MuJoCo states.")
    live.set_defaults(handler=cmd_live)

    inspector = commands.add_parser("inspect", help="Build a local evaluator replay from a MuJoCo --inspect run.")
    inspector.add_argument("run", type=Path, help="Run directory containing report.json.")
    inspector.add_argument("--seed", type=int, required=True)
    inspector.add_argument("--armature", help="ARMATURE checkout (default: $ARMATURE_HOME).")
    inspector.set_defaults(handler=cmd_inspect)

    exporter = commands.add_parser(
        "export", help="Write one episode of a `rah live` run as a static replay page (plain files, no simulator).")
    exporter.add_argument("run", help="Run directory of a `rah live` run.")
    exporter.add_argument("--out", required=True, help="Directory to write the page to.")
    exporter.add_argument("--seed", type=int, help="Default: the first failed episode, else the first.")
    exporter.add_argument("--title", help="Page title (default: rig, task and seed).")
    exporter.set_defaults(handler=cmd_export)

    replay = commands.add_parser("replay", help="Watch a recorded episode in the ARMATURE studio.")
    replay.add_argument("run", help="Run directory, e.g. runs/<timestamp>-<task>-dev.")
    replay.add_argument("--seed", type=int, help="Default: the first failed episode, else the first.")
    replay.add_argument("--armature", help="Path to an ARMATURE checkout (default: $ARMATURE_HOME).")
    replay.add_argument("--port", type=int, default=0, help="Default: any free port.")
    replay.add_argument("--no-open", action="store_true", help="Print the URL without opening a browser.")
    replay.set_defaults(handler=cmd_replay)

    args = parser.parse_args(argv)
    try:
        return args.handler(args)
    except BackendError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
