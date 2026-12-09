"""The protocol client and the simulator adapters come from robot-env-protocol.

Kept as a module so `from rah.backend import Backend, BackendError, ...` keeps working; rah's own
files (viewer pages, rigs, tasks) are found relative to PACKAGE_DIR.
"""

from __future__ import annotations

from pathlib import Path

from robot_env_protocol.adapters import (  # noqa: F401 - re-exported
    ARMATURE_REPO,
    DEFAULT_ARMATURE_HOME,
    DEFAULT_MENAGERIE_HOME,
    DEFAULT_MUJOCO_PYTHON,
    _checkout_siblings,
    backend_command,
    resolve_armature_home,
    resolve_mujoco,
)
from robot_env_protocol.client import PROTOCOL, Backend, BackendError  # noqa: F401 - re-exported

PACKAGE_DIR = Path(__file__).resolve().parent
