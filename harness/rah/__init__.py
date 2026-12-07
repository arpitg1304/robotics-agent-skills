"""robot-harness: run agent-written robot applications against a rig, in simulation or on hardware."""

__version__ = "0.1.0.dev0"

from .backend import Backend, BackendError
from .rig import EpisodeOver, Rig, load_rig, load_task

__all__ = ["Backend", "BackendError", "EpisodeOver", "Rig", "load_rig", "load_task"]
