"""robot-env-protocol: connect any simulator or robot to any harness.

A backend (a simulator adapter, or a robot) speaks a small JSON-lines protocol; a harness drives
it through `Backend`. See PROTOCOL.md for the specification.
"""

__version__ = "0.1.0.dev0"

from .client import PROTOCOL, Backend, BackendError
from .scenes import SceneError, expand_scene

__all__ = ["PROTOCOL", "Backend", "BackendError", "SceneError", "expand_scene", "__version__"]
