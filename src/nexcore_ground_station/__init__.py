import logging

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)

logger = logging.getLogger("nexcore_gs")

from .config import load_config, save_config
from .exceptions import GroundStationError, SerialError, MAVLinkError, ConfigError
from .mavlink import MAVLink

_LAZY_APP_EXPORTS = {"GroundStation", "SerialConn", "Theme", "ScrollFrame", "main"}


def __getattr__(name: str):
    """Lazily import Tkinter GUI classes so headless/CI imports work without tkinter."""
    if name in _LAZY_APP_EXPORTS:
        from . import app as _app

        return getattr(_app, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "GroundStation",
    "SerialConn",
    "MAVLink",
    "Theme",
    "ScrollFrame",
    "main",
    "logger",
    "load_config",
    "save_config",
    "GroundStationError",
    "SerialError",
    "MAVLinkError",
    "ConfigError",
]
