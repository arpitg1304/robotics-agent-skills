"""Local evaluator artifacts. Never serve these files through the policy or live viewer."""
import json
from pathlib import Path

from ..backend import BackendError, PACKAGE_DIR, resolve_armature_home
from ..runner import SEALED_DIR


def inspection_path(run: Path, seed: int) -> Path:
    run = run.resolve()
    return run.parent / SEALED_DIR / run.name / f"episode-{seed}.inspection.json"


def save_inspection(run: Path, seed: int, record: dict) -> None:
    path = inspection_path(run, seed)
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    path.write_text(json.dumps(record, allow_nan=False, separators=(",", ":")), encoding="utf-8")


def build_viewer(run: Path, seed: int, armature: str | None = None) -> Path:
    path = inspection_path(run, seed)
    if not path.is_file():
        raise BackendError(f"No evaluator trace for seed {seed}. Run a MuJoCo policy with --inspect first.")
    source = resolve_armature_home(armature) / "dist" / "robotics-arm-studio.html"
    if not source.is_file():
        raise BackendError("Build ARMATURE with npm run build first.")
    html = source.read_text(encoding="utf-8")
    if "spectator" not in html or "inspectOverlays" not in html:
        raise BackendError("Rebuild ARMATURE with IN-01 spectator support.")
    record = json.loads(path.read_text(encoding="utf-8"))
    if (record.get("format"), record.get("version"), record.get("audience"), record.get("seed")) != (
            "armature-inspection", 1, "evaluator", seed):
        raise BackendError("Unsupported or mismatched evaluator trace.")
    # Policy marks are untrusted text, even when this page is opened from disk.
    encoded = json.dumps(record, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    assets = PACKAGE_DIR / "viewer"
    def read(ext):
        return (assets / f"inspect.{ext}").read_text(encoding="utf-8")
    head, sep, tail = html.rpartition("</body>")
    if not sep:
        raise BackendError("Invalid ARMATURE Studio build")
    page = path.with_suffix(".html")
    page.write_text(head + "<style>" + read("css") + "</style>" + read("html") +
                    '<script type="application/json" id="inspectionData">' + encoded +
                    "</script><script>" + read("js") + "</script></body>" + tail, encoding="utf-8")
    return page
