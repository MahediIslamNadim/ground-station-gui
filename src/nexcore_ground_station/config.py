"""Configuration management for the ground station application.

Provides JSON-based configuration loading and saving with sensible defaults.
Configuration is merged from a user-provided file over a deep copy of the
built-in defaults so DEFAULT_CONFIG is never mutated in place.
"""

import copy
import json
import os
import tempfile
from pathlib import Path
from typing import Any, Optional

from .exceptions import ConfigError

DEFAULT_CONFIG: dict[str, Any] = {
    "serial": {
        "baud": 115200,
        "timeout": 0.005,
        "auto_connect": False,
    },
    "wifi": {
        "port": 23,
        "timeout": 0.01,
    },
    "display": {
        "theme": "dark",
        "update_interval_ms": 50,
    },
    "logging": {
        "level": "INFO",
        "file": "",
    },
}


def load_config(path: Optional[str] = None) -> dict[str, Any]:
    """Load configuration from a JSON file, merged with defaults.

    If no path is given, checks the GS_CONFIG environment variable,
    then falls back to 'config.json' in the current directory.

    Args:
        path: Optional path to the JSON config file.

    Returns:
        A dict containing the merged configuration.

    Raises:
        ConfigError: If the config file cannot be read, contains invalid JSON,
            or does not have a JSON object as its root.
    """
    if path is None:
        path = os.environ.get("GS_CONFIG", "config.json")
    config_path = Path(path)
    merged = copy.deepcopy(DEFAULT_CONFIG)

    if config_path.exists():
        try:
            with open(config_path, encoding="utf-8") as f:
                user_config = json.load(f)
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigError(f"Failed to load config from {config_path}: {exc}") from exc

        if not isinstance(user_config, dict):
            raise ConfigError(
                f"Invalid config in {config_path}: root JSON value must be an object"
            )

        _deep_merge(merged, user_config)

    return merged


def save_config(config: dict[str, Any], path: str = "config.json") -> None:
    """Atomically save configuration to a JSON file.

    Args:
        config: Configuration dict to save.
        path: File path to write to.

    Raises:
        ConfigError: If config is not a dict or cannot be serialized/written.
    """
    if not isinstance(config, dict):
        raise ConfigError("Configuration must be a dictionary")

    target = Path(path)
    tmp_path: Optional[str] = None
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=str(target.parent),
            prefix=".config_tmp_",
            suffix=".json",
            delete=False,
        ) as tmp:
            tmp_path = tmp.name
            json.dump(config, tmp, indent=2)
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp_path, target)
        tmp_path = None
    except (OSError, TypeError, ValueError) as exc:
        raise ConfigError(f"Failed to save config to {target}: {exc}") from exc
    finally:
        if tmp_path and os.path.exists(tmp_path):
            try:
                os.unlink(tmp_path)
            except OSError:
                pass


def _deep_merge(base: dict, override: dict) -> None:
    """Recursively merge override dict into base dict.

    Args:
        base: The target dict to merge into.
        override: The source dict with override values.
    """
    for key, value in override.items():
        if key in base and isinstance(base[key], dict) and isinstance(value, dict):
            _deep_merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)
