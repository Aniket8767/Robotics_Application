"""Load config/settings.yaml (one file for all three nodes) with env overrides.

Environment variables (handy in docker-compose.yml) override the file:
  MQTT_HOST, MQTT_PORT, EXIT_WHEN_DONE (true/false), IODD_FILE
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

PACKAGE = "robotics_app"


def package_share() -> Path:
    """Installed package folder (ROS), or the source tree when running tests."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PACKAGE))
    except Exception:
        return Path(__file__).resolve().parents[1]


def load_settings(path: str | Path | None = None) -> dict[str, Any]:
    path = Path(path) if path else package_share() / "config" / "settings.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"Settings file not found: {path}")
    with open(path, encoding="utf-8") as f:
        settings = yaml.safe_load(f) or {}

    mqtt = settings.setdefault("mqtt", {})
    if os.environ.get("MQTT_HOST"):
        mqtt["host"] = os.environ["MQTT_HOST"]
    if os.environ.get("MQTT_PORT"):
        mqtt["port"] = int(os.environ["MQTT_PORT"])
    if os.environ.get("EXIT_WHEN_DONE"):
        settings.setdefault("pick_place", {})["exit_when_done"] = \
            os.environ["EXIT_WHEN_DONE"].strip().lower() in ("1", "true", "yes")
    if os.environ.get("IODD_FILE"):
        settings["iodd_file"] = os.environ["IODD_FILE"]
    return settings


def iodd_path(settings: dict[str, Any]) -> Path:
    configured = settings.get("iodd_file") or ""
    if configured:
        return Path(configured)
    return package_share() / "iodd" / "TwoGrip-TG200-IODD1.1.xml"
