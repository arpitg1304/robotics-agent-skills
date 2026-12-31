"""`rah export`: turn one episode of a `rah live` run into a static replay page.

The page needs no simulator: it shows the policy's steps with their checks, inputs, results,
tool state and overhead keyframes, and, when the run was recorded with `--frames`, an
animation of the scene that follows the steps. Plain files, so it can be opened locally or
hosted anywhere (GitHub Pages, an artifact store).
"""

from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

from .backend import PACKAGE_DIR, BackendError

VIEWER = PACKAGE_DIR / "viewer" / "replay_static.html"
REPORT_FIELDS = ("seed", "outcome", "success", "progress", "goal", "goal_error_m", "first_failed_step",
                 "returned_early", "steps", "step_budget")


def pick_seed(run_dir: Path, report: dict, seed: int | None) -> int:
    # A reused run directory may still contain episodes from earlier runs;
    # only the current report's seeds with step records are exportable.
    available = sorted({e["seed"] for e in report["episodes"]
                        if (run_dir / f"episode-{e['seed']}" / "steps.jsonl").is_file()})
    if not available:
        raise BackendError(f"No episodes with step records in {run_dir}. `rah export` works on `rah live` runs.")
    if seed is None:
        failed = [e["seed"] for e in report["episodes"] if not e["success"] and e["seed"] in available]
        return failed[0] if failed else available[0]
    if seed not in available:
        raise BackendError(f"No episode for seed {seed} in {run_dir}. Available: {available}")
    return seed


def export(run_dir: Path, out_dir: Path, seed: int | None = None, title: str | None = None) -> Path:
    report_file = run_dir / "report.json"
    if not report_file.is_file():
        raise BackendError(f"{report_file} not found. Give a run directory, e.g. runs/<timestamp>-<task>-dev-live.")
    report = json.loads(report_file.read_text(encoding="utf-8"))
    seed = pick_seed(run_dir, report, seed)
    episode_dir = run_dir / f"episode-{seed}"
    episode = next(e for e in report["episodes"] if e["seed"] == seed)

    out_dir.mkdir(parents=True, exist_ok=True)
    steps = [json.loads(line) for line in (episode_dir / "steps.jsonl").read_text(encoding="utf-8").splitlines()]
    written: dict[str, str] = {}  # content hash -> file: a step's "after" is often the next one's "before"
    for step in steps:
        for key in ("keyframe_before", "keyframe_after"):
            frame = step.get(key)
            if frame:
                data = (run_dir / frame["file"]).read_bytes()
                digest = hashlib.sha256(data).hexdigest()[:16]
                if digest not in written:
                    written[digest] = f"keyframes/{len(written):03d}.png"
                    (out_dir / "keyframes").mkdir(exist_ok=True)
                    (out_dir / written[digest]).write_bytes(data)
                frame["file"] = written[digest]

    frames = []
    for source in sorted((episode_dir / "frames").glob("*.jpg")) if (episode_dir / "frames").is_dir() else []:
        (out_dir / "frames").mkdir(exist_ok=True)
        shutil.copyfile(source, out_dir / "frames" / source.name)
        frames.append({"tick": int(source.stem), "file": f"frames/{source.name}"})

    replay = {
        "format": "rah-static-replay-v1",
        "title": title or f"{report['rig']} · {report['task']} · seed {seed}",
        "rig": report["rig"],
        "task": report["task"],
        "instruction": report.get("instruction", ""),
        "split": report.get("split"),
        "app_digest": report.get("app_digest"),
        "backend": {k: report.get("backend", {}).get(k) for k in ("backend", "version", "fidelity")},
        "control_hz": 30,
        "report": {k: episode.get(k) for k in REPORT_FIELDS},
        "steps": steps,
        "frames": frames,
    }
    (out_dir / "replay.json").write_text(json.dumps(replay), encoding="utf-8")
    shutil.copyfile(VIEWER, out_dir / "index.html")
    return out_dir / "index.html"
