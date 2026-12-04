"""TDCR continuum-arm control package."""

from .config import ArmConfig
from .backend import RealBackend, SimBackend
from .arm import Arm, SafetyError

__all__ = ["ArmConfig", "RealBackend", "SimBackend", "Arm", "SafetyError"]
__version__ = "0.1.0"
