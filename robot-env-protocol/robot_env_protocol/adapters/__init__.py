"""The reference adapters that ship with the protocol, and how to find and install them.

- `armature`: the ARMATURE simulator (Node.js), loaded at run time from its own checkout.
- `mujoco`: MuJoCo with MuJoCo Menagerie robot models, run in its own Python environment.
- `command`: any executable that speaks the protocol on stdin and stdout.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

from ..client import BackendError

ADAPTERS_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = ADAPTERS_DIR.parent
ARMATURE_REPO = "https://github.com/arpitg1304/armature.git"
MENAGERIE_REPO = "https://github.com/google-deepmind/mujoco_menagerie.git"
MENAGERIE_ROBOTS = ["franka_emika_panda", "robotstudio_so101"]

# Where installed simulators live unless configured otherwise (the harness's cache, so existing
# installs keep working).
CACHE_HOME = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "robot-harness"
DEFAULT_ARMATURE_HOME = CACHE_HOME / "armature"
DEFAULT_MUJOCO_PYTHON = CACHE_HOME / "mujoco-venv" / "bin" / "python"
DEFAULT_MENAGERIE_HOME = CACHE_HOME / "mujoco_menagerie"


def _checkout_siblings(package_dir: Path = PACKAGE_DIR) -> list[Path]:
    """ARMATURE cloned next to this repository, when running from a source checkout.

    An installed package has no pyproject.toml beside it, and its parents are site-packages,
    so there is nothing meaningful to look next to. Both spellings are tried because Linux
    file systems are case-sensitive and the README clones it as `armature`.
    """
    if not (package_dir.parent / "pyproject.toml").is_file():
        return []
    repo_parent = package_dir.parent.parent.parent
    return [repo_parent / "armature", repo_parent / "ARMATURE"]


def resolve_armature_home(configured: str | None = None) -> Path:
    """Find the ARMATURE checkout: explicit setting, $ARMATURE_HOME, the default install
    location, then a checkout next to this repository."""
    for candidate in (configured, os.environ.get("ARMATURE_HOME"), DEFAULT_ARMATURE_HOME, *_checkout_siblings()):
        if not candidate:
            continue
        home = Path(candidate).expanduser().resolve()
        if (home / "src" / "simulation" / "environment.js").is_file():
            return home
    raise BackendError(
        "ARMATURE simulator not found. Run `rah setup armature` to install it, or point "
        "ARMATURE_HOME at an existing checkout where `npm ci` has been run."
    )


def resolve_mujoco(spec: dict) -> tuple[str, Path]:
    """The Python that has `mujoco` installed, and the MuJoCo Menagerie checkout."""
    python = spec.get("python") or os.environ.get("RAH_MUJOCO_PYTHON") or str(DEFAULT_MUJOCO_PYTHON)
    menagerie = Path(spec.get("menagerie") or os.environ.get("MENAGERIE_HOME") or DEFAULT_MENAGERIE_HOME).expanduser()
    if not Path(python).is_file():
        raise BackendError(f"No Python with MuJoCo at {python}. Run `rah setup mujoco`, or set RAH_MUJOCO_PYTHON.")
    if not (menagerie / "franka_emika_panda" / "panda.xml").is_file():
        raise BackendError(f"MuJoCo Menagerie not found at {menagerie}. Run `rah setup mujoco`, or set MENAGERIE_HOME.")
    return python, menagerie


def backend_command(spec: dict) -> list[str]:
    """The command line that starts the backend a rig names."""
    kind = spec.get("type")
    if kind == "mujoco":
        python, menagerie = resolve_mujoco(spec)
        return [python, str(ADAPTERS_DIR / "mujoco" / "bridge.py"), str(menagerie)]
    if kind == "armature":
        node = shutil.which("node")
        if not node:
            raise BackendError("The armature backend needs Node.js 22+ on PATH.")
        home = resolve_armature_home(spec.get("home"))
        if not (home / "node_modules" / "esbuild").is_dir():
            raise BackendError(f"Run `npm ci` in {home}: the backend bundles the simulator with esbuild.")
        return [node, str(ADAPTERS_DIR / "armature" / "bridge.mjs"), str(home)]
    if kind == "command":
        return list(spec["argv"])
    raise BackendError(f"Unknown backend type: {kind!r}")


def setup_armature(target: Path | None = None, update: bool = False, build: bool = True) -> Path:
    """Clone ARMATURE and install its JavaScript dependencies; build the studio page if asked."""
    target = (target or DEFAULT_ARMATURE_HOME).expanduser().resolve()
    missing = [tool for tool in ("git", "node", "npm") if not shutil.which(tool)]
    if missing:
        raise BackendError(f"{', '.join(missing)} not found on PATH. ARMATURE needs git and Node.js 22+.")
    if (target / ".git").is_dir():
        print(f"ARMATURE already at {target}")
        if update:
            subprocess.run(["git", "-C", str(target), "pull", "--ff-only"], check=True)
    else:
        target.parent.mkdir(parents=True, exist_ok=True)
        print(f"Cloning {ARMATURE_REPO} into {target}")
        subprocess.run(["git", "clone", "--depth", "1", ARMATURE_REPO, str(target)], check=True)
    subprocess.run(["npm", "ci", "--no-audit", "--no-fund"], cwd=target, check=True)
    if build:
        # The standalone studio page: watching runs, browser-rendered cameras and replays.
        subprocess.run(["npm", "run", "build"], cwd=target, check=True)
    return target


def setup_mujoco(update: bool = False) -> tuple[Path, Path]:
    """A Python environment with MuJoCo, kept apart from the caller's, and the Menagerie models."""
    venv = DEFAULT_MUJOCO_PYTHON.parent.parent
    uv = shutil.which("uv")
    if not DEFAULT_MUJOCO_PYTHON.is_file():
        venv.parent.mkdir(parents=True, exist_ok=True)
        if uv:
            subprocess.run([uv, "venv", str(venv), "--python", "3.12", "-q"], check=True)
        else:
            subprocess.run([sys.executable, "-m", "venv", str(venv)], check=True)
    # Check the packages, not just the environment: an install that failed partway is repaired here.
    importable = subprocess.run([str(DEFAULT_MUJOCO_PYTHON), "-c", "import mujoco, numpy"], capture_output=True).returncode == 0
    if update or not importable:
        upgrade = ["--upgrade"] if update else []
        if uv:
            subprocess.run([uv, "pip", "install", "--python", str(DEFAULT_MUJOCO_PYTHON), "-q", *upgrade, "mujoco", "numpy"],
                           check=True)
        else:
            subprocess.run([str(DEFAULT_MUJOCO_PYTHON), "-m", "pip", "install", "-q", *upgrade, "mujoco", "numpy"], check=True)
    print(f"MuJoCo Python: {DEFAULT_MUJOCO_PYTHON}")
    if (DEFAULT_MENAGERIE_HOME / ".git").is_dir():
        if update:
            subprocess.run(["git", "-C", str(DEFAULT_MENAGERIE_HOME), "pull", "--ff-only"], check=True)
    else:
        # Only the robots the adapter uses: the whole collection is about 2.5 GB, these about 70 MB.
        subprocess.run(["git", "clone", "--depth", "1", "--filter=blob:none", "--sparse", MENAGERIE_REPO,
                        str(DEFAULT_MENAGERIE_HOME)], check=True)
        subprocess.run(["git", "-C", str(DEFAULT_MENAGERIE_HOME), "sparse-checkout", "set", *MENAGERIE_ROBOTS],
                       check=True)
    print(f"MuJoCo Menagerie: {DEFAULT_MENAGERIE_HOME}")
    return DEFAULT_MUJOCO_PYTHON, DEFAULT_MENAGERIE_HOME
