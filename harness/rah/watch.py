"""Local read-only spectator for public experiment revisions."""

import difflib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import secrets
import sys

from . import bench, experiment, verification


def _status(root):
    history = experiment.history(root)
    if history["revisions"]:
        try:
            report = verification.report(root)
            if report["revisionCount"] != len(history["revisions"]):
                raise ValueError("Revision arrived during refresh.")
            history["comparison"] = {key: report[key] for key in ("selected", "dev", "heldOut")}
        except (OSError, ValueError, KeyError, TypeError):
            # A damaged aggregate should not prevent public replay.
            history["comparison"] = None
    runs = sorted(root.glob("improve-*/summary.json"), key=lambda p: p.stat().st_mtime_ns)
    if runs:
        summary = json.loads(runs[-1].read_bytes())
        history["loop"] = {key: summary[key] for key in ("stop", "selected", "iterations", "attempts", "trials", "maxTrials")}
    return history


def _clip(root, version, seed):
    history = experiment.history(root)
    if not 1 <= version <= len(history["revisions"]) or seed not in history["seeds"]:
        raise ValueError("Unknown trial.")
    revision = history["revisions"][version - 1]
    folder = root / revision["directory"]
    score = experiment._load(folder / "score.json")
    row = next(r for r in score["rows"] if r["seed"] == seed)
    path = folder / f"seed-{seed}.json"
    if not path.exists():
        return {"row": row, "frames": []}
    raw = path.read_bytes()
    if "recordings" in revision and bench._digest(raw) != revision["recordings"].get(str(seed)):
        raise ValueError("Recording changed.")
    data = json.loads(raw)
    if (bench._digest(bench._json(data["project"])) != row["projectHash"]
            or len(data["frames"]) != row["ticks"] + 1):
        raise ValueError("Replay does not match the scored scene.")
    return {**data, "row": row, "source": (folder / "policy.py").read_text(encoding="ascii")}


def serve(root, armature, *, demo=False, launch=False):
    experiment.history(root)
    studio = (bench._home(armature) / "dist/robotics-arm-studio.html").read_bytes()
    # Leave the full Studio UI dormant. The viewer only uses createPolicyView.
    studio = studio.replace(b"<head>", b"<head><script>window.ARMATURE_TEST=true</script>", 1)
    viewer = Path(__file__).parent / "viewer"
    trials = (viewer / "experiment.html").read_bytes()
    page = (viewer / "repair.html").read_bytes() if demo else trials
    prefix = "/" + secrets.token_urlsafe(24) + "/"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.headers.get("Host") != host or not self.path.startswith(prefix):
                return self.send_error(404)
            route = self.path[len(prefix):]
            kind = "application/json"
            try:
                if route == "":
                    body, kind = page, "text/html"
                elif demo and route == "trials":
                    body, kind = trials, "text/html"
                elif route == "studio":
                    body, kind = studio, "text/html"
                elif route == "history":
                    body = bench._json(_status(root))
                elif match := re.fullmatch(r"diff/(\d{1,8})/(\d{1,8})", route):
                    before, after = map(int, match.groups())
                    revisions = experiment.history(root)["revisions"]
                    if not 1 <= before < after <= len(revisions):
                        return self.send_error(404)
                    def source(n):
                        return (root / revisions[n-1]["directory"] / "policy.py").read_text().splitlines(True)
                    kind = "text/plain"
                    body = "".join(difflib.unified_diff(source(before), source(after), n=1)).encode()
                elif match := re.fullmatch(r"clip/(\d{1,8})/(\d{1,10})", route):
                    body = bench._json(_clip(root, int(match[1]), int(match[2])))
                else:
                    return self.send_error(404)
            except (OSError, ValueError, KeyError, TypeError):
                return self.send_error(409, "Experiment unavailable")
            self.send_response(200)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "frame-ancestors 'self'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        host = f"127.0.0.1:{server.server_port}"
        url = f"http://{host}{prefix}"
        print(f"Open {url}  ·  Ctrl+C to stop", file=sys.stderr, flush=True)
        if launch:
            import webbrowser
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            return 0
