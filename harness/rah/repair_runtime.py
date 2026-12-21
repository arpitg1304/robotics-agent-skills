"""Install the simulator tested with this repair demo, separately from user checkouts."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from robot_env_protocol.adapters import ARMATURE_REPO, CACHE_HOME

ARMATURE_REVISION = "d57752ce9bea9cda192ec75fc4766682f4e3dacf"
BUILD_FILES = ("dist/armature-experiment.mjs", "dist/robotics-arm-studio.html",
               "node_modules/esbuild/package.json")


def _run(folder, *args, capture=False):
    result = subprocess.run(args, cwd=folder, text=True,
                            stdout=subprocess.PIPE if capture else sys.stderr)
    if result.returncode:
        raise ValueError(f"{' '.join(args[:2])} failed in {folder}. See the output above.")
    return result.stdout.strip() if capture else None


def install():
    """Publish only complete builds. Never pull, reset or clean an existing checkout."""
    missing = [tool for tool in ("git", "node", "npm") if not shutil.which(tool)]
    if missing:
        raise ValueError(f"Missing {', '.join(missing)}. Install Git and Node.js 22+ with npm.")
    node = _run(None, "node", "--version", capture=True)
    if int(node.lstrip("v").split(".")[0]) < 22:
        raise ValueError(f"Found Node.js {node}. Install Node.js 22+ with npm.")
    parent = CACHE_HOME / "repair"
    target = parent / ARMATURE_REVISION
    if not target.exists():
        parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=parent) as stage:
            print(f"Fetching Armature {ARMATURE_REVISION[:12]}…", file=sys.stderr)
            _run(stage, "git", "init", "--quiet")
            _run(stage, "git", "fetch", "--depth=1", ARMATURE_REPO, ARMATURE_REVISION)
            _run(stage, "git", "checkout", "--quiet", "--detach", ARMATURE_REVISION)
            print("Installing dependencies and building Armature…", file=sys.stderr)
            _run(stage, "npm", "ci", "--no-audit", "--no-fund")
            _run(stage, "npm", "run", "build")
            _validate(Path(stage))
            Path(stage).rename(target)
    else:
        _validate(target)
    return target.resolve()


def _validate(home):
    if (not (home / ".git").is_dir()
            or _run(home, "git", "rev-parse", "HEAD", capture=True) != ARMATURE_REVISION
            or _run(home, "git", "status", "--porcelain", "--untracked-files=no", capture=True)
            or not all((home / name).is_file() for name in BUILD_FILES)):
        raise ValueError(f"Incomplete or modified Armature runtime. Move {home} aside and rerun --setup.")
