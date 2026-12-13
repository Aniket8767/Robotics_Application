"""SIMULATED camera scene (no real camera is involved).

Builds the detection frames that `vision_publisher_node` publishes. The list
of objects comes from config/settings.yaml, so the demo deliberately contains
good detections and bad ones (low confidence, invalid depth, out of reach).
"""

from __future__ import annotations

import math
import random
from typing import Any


def camera_to_parent_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Roll/pitch/yaw (radians) -> quaternion (x, y, z, w), as used by TF."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _as_float(value: Any) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def build_frame(objects: list[dict], frame_id: str, stamp: float,
                noise_std: float = 0.0, rng: random.Random | None = None) -> dict:
    """One camera frame: every configured object becomes one detection entry.

    The simulated camera sets valid=False itself when it has no usable depth
    (non-finite coordinates), like a real RGB-D camera reporting a dropout.
    """
    detections = []
    for obj in objects:
        raw = [_as_float(v) for v in obj.get("position_camera", [])]
        finite = len(raw) == 3 and all(math.isfinite(v) for v in raw)
        entry: dict[str, Any] = {
            "id": str(obj["id"]),
            "class": obj.get("class", "object"),
            "confidence": float(obj.get("confidence", 0.0)),
            "valid": bool(obj.get("valid", True)) and finite,
            "yaw": float(obj.get("yaw", 0.0)),
            "position": None,
        }
        if finite:
            if noise_std > 0 and rng is not None:
                raw = [v + rng.gauss(0.0, noise_std) for v in raw]
            entry["position"] = {"x": round(raw[0], 4), "y": round(raw[1], 4), "z": round(raw[2], 4)}
        detections.append(entry)
    return {"stamp": stamp, "frame_id": frame_id, "detections": detections}
