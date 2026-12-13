"""Detection message format, coordinate transform and filtering rules.

The vision node publishes a JSON document on the ROS topic /vision/detections
(std_msgs/String). Example:

    {"stamp": 1765600000.1, "frame_id": "camera_link",
     "detections": [{"id": "box_1", "class": "box", "confidence": 0.96, "valid": true,
                     "position": {"x": -0.05, "y": -0.2, "z": 0.97}, "yaw": 0.0}]}

The pick-and-place node turns each entry into a `Detection`, transforms it to
the robot base frame with TF, and runs `check_detection()` before any motion.
Pure Python (no ROS), so every rule is unit tested.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass

from . import ur5e_kinematics as kin


@dataclass(frozen=True)
class Detection:
    obj_id: str
    obj_class: str
    confidence: float
    valid: bool
    position: tuple[float, float, float] | None   # in `frame_id`
    yaw: float
    frame_id: str


@dataclass(frozen=True)
class FilterConfig:
    min_confidence: float = 0.7
    table_z_min: float = -0.05          # object must lie on/near the table (base frame, m)
    table_z_max: float = 0.40
    min_radius: float = 0.20            # keep away from the robot's own base column
    max_reach: float = 0.80             # from the shoulder joint, below the 0.85 m spec
    tcp_offset: float = 0.15            # tool0 -> fingertip distance of the gripper
    approach_height: float = 0.10       # pre-grasp height above the grasp pose


@dataclass(frozen=True)
class CheckResult:
    ok: bool
    reason: str
    position_base: tuple[float, float, float] | None = None


def parse_detections(text: str) -> list[Detection]:
    """Parse the JSON published by the vision node. Malformed entries are skipped."""
    doc = json.loads(text)
    frame = doc.get("frame_id", "camera_link")
    result = []
    for d in doc.get("detections", []):
        if not isinstance(d, dict) or "id" not in d:
            continue
        pos = d.get("position")
        position = None
        if isinstance(pos, dict) and all(k in pos for k in "xyz"):
            try:
                position = (float(pos["x"]), float(pos["y"]), float(pos["z"]))
            except (TypeError, ValueError):
                position = None
        try:
            confidence = float(d.get("confidence", 0.0))
        except (TypeError, ValueError):
            confidence = 0.0
        result.append(Detection(
            obj_id=str(d["id"]), obj_class=str(d.get("class", "object")),
            confidence=confidence, valid=bool(d.get("valid", False)),
            position=position, yaw=float(d.get("yaw", 0.0) or 0.0), frame_id=frame))
    return result


def transform_point(point: tuple[float, float, float],
                    translation: tuple[float, float, float],
                    quaternion: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Apply a TF transform (translation + quaternion x,y,z,w) to a point.

    This is the same maths tf2 uses: p_target = R(q) * p_source + t.
    """
    x, y, z, w = quaternion
    px, py, pz = point
    # Rotate the point by the quaternion (expanded rotation-matrix form).
    rx = (1 - 2 * (y * y + z * z)) * px + 2 * (x * y - z * w) * py + 2 * (x * z + y * w) * pz
    ry = 2 * (x * y + z * w) * px + (1 - 2 * (x * x + z * z)) * py + 2 * (y * z - x * w) * pz
    rz = 2 * (x * z - y * w) * px + 2 * (y * z + x * w) * py + (1 - 2 * (x * x + y * y)) * pz
    return (rx + translation[0], ry + translation[1], rz + translation[2])


def precheck(det: Detection, cfg: FilterConfig) -> CheckResult:
    """Checks that do not need TF: validity flag, finite position, confidence."""
    if not det.valid:
        return CheckResult(False, "camera marked detection as invalid")
    if det.position is None or not all(math.isfinite(v) for v in det.position):
        return CheckResult(False, "position is missing or not a finite number")
    if not math.isfinite(det.confidence) or det.confidence < cfg.min_confidence:
        return CheckResult(False, f"confidence {det.confidence:.2f} below threshold {cfg.min_confidence:.2f}")
    return CheckResult(True, "ok")


def check_reach(position_base: tuple[float, float, float], cfg: FilterConfig,
                yaw: float = 0.0) -> CheckResult:
    """Is the object (in base_link) inside the workspace and solvable by IK?"""
    x, y, z = position_base
    if not cfg.table_z_min <= z <= cfg.table_z_max:
        return CheckResult(False, f"height z={z:.3f} m outside table range "
                                  f"[{cfg.table_z_min}, {cfg.table_z_max}]", position_base)
    radius = math.hypot(x, y)
    if radius < cfg.min_radius:
        return CheckResult(False, f"too close to robot base (r={radius:.3f} m < {cfg.min_radius} m)",
                           position_base)
    for label, height in (("grasp", cfg.tcp_offset), ("pre-grasp", cfg.tcp_offset + cfg.approach_height)):
        tool = (x, y, z + height)
        dist = math.dist(tool, (0.0, 0.0, kin.D1))
        if dist > cfg.max_reach:
            return CheckResult(False, f"out of reach: {label} point is {dist:.3f} m from the "
                                      f"shoulder (max {cfg.max_reach} m)", position_base)
        if not kin.inverse(kin.pose_matrix(tool, kin.tool_down_rotation(yaw))):
            return CheckResult(False, f"no inverse-kinematics solution for {label} pose", position_base)
    return CheckResult(True, "ok", position_base)
