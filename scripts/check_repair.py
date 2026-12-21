"""Mandatory CI smoke test for both source and installed repair CLIs."""
import json
from pathlib import Path
import subprocess
import sys
from urllib.request import urlopen


def check(cli):
    command = [*cli, "demo", "repair", "--setup"]
    report = json.loads(subprocess.check_output([*command, "--check"]))
    if (report["scores"] != [0, 3, 4] or report["seeds"] != [42, 43, 44, 45]
            or report["failure"]["step"] != "Grasp" or report["failure"]["tick"] != 114):
        raise RuntimeError(f"Unexpected repair result: {report}")
    print(report, file=sys.stderr)

    # A second launch must serve the saved recordings, including packaged viewer assets.
    with subprocess.Popen([*command, "--no-open"], stderr=subprocess.PIPE, text=True) as server:
        try:
            reused = False
            for line in server.stderr:
                print(line, file=sys.stderr, end="")
                if "Checking saved recordings" in line:
                    reused = True
                if line.startswith("Open http://127.0.0.1:"):
                    url = line.split()[1]
                    break
            else:
                raise RuntimeError("Viewer exited before opening a local URL")
            if not reused:
                raise RuntimeError("Second launch did not reuse the recordings")
            for route in ("", "trials", "studio", "clip/1/42"):
                with urlopen(url + route, timeout=15) as response:
                    if route.startswith("clip"):
                        if not json.load(response)["frames"]:
                            raise RuntimeError("Empty grasp recording")
                    elif b"<html" not in response.read(1024).lower():
                        raise RuntimeError(f"Expected HTML for {route}")
        finally:
            server.terminate()
    return Path(report["armature"])


if __name__ == "__main__":
    print(check(sys.argv[1:]))
