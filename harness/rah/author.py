"""JSON CLI for evaluator-side ARMATURE projects."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_env_protocol.client import BackendError


def register(commands) -> None:
    parser = commands.add_parser("author", help="Create, check and run a Studio project using JSON.")
    parser.add_argument("op", nargs="?", help="catalog, library, inspect, validate, patch, preview, run or export. "
                        "Omit to read a complete JSON request from stdin.")
    parser.add_argument("--request", type=Path, help="JSON request file. Use - for stdin (default for patch).")
    parser.add_argument("--project", type=Path, help="Studio project JSON file.")
    parser.add_argument("--query", help="Library search terms, including category or type ID.")
    parser.add_argument("--role", choices=["part", "fixture"], help="Library object role.")
    parser.add_argument("--max-grip", type=float, help="Maximum nominal grip width in metres.")
    parser.add_argument("--offset", type=int, help="Library result offset (16 per page).")
    parser.add_argument("--backend", help="Studio project engine (cannon).")
    parser.add_argument("--seed", type=int, help="Override the seed for preview or run.")
    parser.add_argument("--max-steps", type=int, help="Simulation tick budget for run.")
    parser.add_argument("--summary", action="store_true", help="Return a projectIndex without mesh bytes in place of the project.")
    parser.add_argument("--timeout", type=float, default=120, help="Wall-clock budget in seconds (default 120).")
    parser.add_argument("--out", type=Path, help="Save artifacts in a new directory and omit project bytes from stdout.")
    parser.add_argument("--armature", help="ARMATURE checkout with a built experiment module.")
    parser.set_defaults(handler=command)


def _request(args) -> dict:
    if args.request is not None and args.request != Path("-"):
        data = json.loads(args.request.read_bytes())
    elif args.request is not None or args.op in (None, "patch"):
        data = json.load(sys.stdin)
    else:
        data = {}
    if not isinstance(data, dict):
        raise ValueError("Request must be a JSON object.")
    options = {"op": args.op, "backend": args.backend, "seed": args.seed, "maxSteps": args.max_steps}
    search = {"query": args.query, "role": args.role, "maxGrip": args.max_grip, "offset": args.offset}
    if any(v is not None for v in search.values()) and (args.op or data.get("op")) != "library":
        raise ValueError("Search options require the library operation.")
    options.update(search)
    fields = {key: value for key, value in options.items() if value is not None}
    if args.project is not None:
        fields["project"] = json.loads(args.project.read_bytes())
    for key, value in fields.items():
        if key in data:
            raise ValueError(f"Provide {key} either in JSON or as a CLI argument, not both.")
        data[key] = value
    return data


def _project_index(project: dict) -> dict:
    # Keep the real project (and its revision) intact for export and subsequent edits.
    index = {k: v for k, v in project.items() if k not in ("assets", "entities")}
    index["assets"] = {name: {k: asset[k] for k in ("id", "format", "importOptions") if k in asset}
                       for name, asset in project.get("assets", {}).items()}
    index["entities"] = []
    for item in project["entities"]:
        row = {k: v for k, v in item.items() if k != "collision"}
        if item.get("collision"):
            collider = item["collision"]
            row["collision"] = {"kind": collider["kind"], "partCount": len(collider.get("parts", []))}
        index["entities"].append(row)
    return index


def _save(out: Path, response: dict) -> dict:
    """Publish one complete bundle, even for a failed simulation. Never edit the input."""
    out.parent.mkdir(parents=True, exist_ok=True)
    artifacts = {"report": str(out / "report.json")}
    with TemporaryDirectory(dir=out.parent, prefix=".author-") as tmp:
        for key in ("project", "manifest", "result", "catalog", "library", "diagnostics", "repairs"):
            if key in response:
                filename = key + ".json"
                (Path(tmp) / filename).write_text(json.dumps(response[key], ensure_ascii=False, allow_nan=False)
                                                  + "\n", encoding="utf-8")
                artifacts[key] = str(out / filename)
        summary = {k: v for k, v in response.items() if k not in artifacts and k != "projectIndex"}
        (Path(tmp) / "report.json").write_text(json.dumps(summary, allow_nan=False) + "\n", encoding="utf-8")
        if out.exists() or out.is_symlink():
            raise FileExistsError(f"Choose a new output directory. {out} exists.")
        Path(tmp).rename(out)
    return artifacts


def command(args) -> int:
    try:
        # Older protocol installations should still support the other rah commands.
        try:
            from robot_env_protocol.adapters.armature.author import author
        except ImportError as exc:
            raise BackendError("Install a matching robot-env-protocol release with Studio authoring.") from exc
        if args.out is not None and (args.out.exists() or args.out.is_symlink()):
            raise FileExistsError(f"Choose a new output directory. {args.out} exists.")
        status, response = author(_request(args), home=args.armature, timeout=args.timeout)
        if "project" in response and args.summary:
            response["projectIndex"] = _project_index(response["project"])
        if args.out is not None and status != 2:
            response["artifacts"] = _save(args.out, response)
        if "project" in response and (args.summary or "artifacts" in response):
            del response["project"]
        print(json.dumps(response, allow_nan=False, ensure_ascii=False))
        return status
    except (ValueError, OSError, RecursionError, BackendError, KeyboardInterrupt) as exc:
        code = ("interrupted" if isinstance(exc, KeyboardInterrupt) else
                "timeout" if isinstance(exc, TimeoutError) else
                "adapter_error" if isinstance(exc, BackendError) else
                "io_error" if isinstance(exc, OSError) else "invalid_request")
        message = str(exc) or "Studio authoring interrupted."
        print(json.dumps({"ok": False, "errors": [{"code": code, "message": message}], "warnings": []}))
        return 130 if code == "interrupted" else 2
