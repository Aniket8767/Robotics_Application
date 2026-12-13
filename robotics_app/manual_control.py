"""Manual control commands from the dashboard (pure Python, no ROS).

Topics (`robot/control/<kind>`), handled by pick_place_node:

  robot/control/joints        {"positions": [6 joint angles, radians]}
  robot/control/home          {}
  robot/control/restart_demo  {}

Every command is checked here BEFORE the robot moves:
  * exactly 6 finite numbers,
  * each joint inside the UR5e joint limits,
  * no joint, the flange or the grasp point below the table (z < 0).
The node adds one more rule: nothing is accepted while the demo is running.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

from . import ur5e_kinematics as kin
from .sim_view import arm_frames, tcp_position

TABLE_Z = 0.0


class ControlError(ValueError):
    """The command was refused; the message says why (shown on the dashboard)."""


@dataclass
class ManualCommand:
    kind: str                                   # "move" | "restart_demo"
    positions: Optional[list[float]] = field(default=None)


def check_joints(q: Sequence[float], tcp_offset: float) -> list[float]:
    """Return q as floats, or raise ControlError if it is not a safe, valid pose."""
    if not isinstance(q, (list, tuple)) or len(q) != 6 or \
            not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in q):
        raise ControlError("expected 6 joint values (finite numbers, radians)")
    q = [float(v) for v in q]
    for name, value, (low, high) in zip(kin.JOINT_NAMES, q, kin.JOINT_LIMITS):
        if not low <= value <= high:
            raise ControlError(f"{name} = {value:.3f} rad is outside its limits [{low:.3f}, {high:.3f}]")
    lowest = min(f["p"][2] for f in arm_frames(q)[2:])
    lowest = min(lowest, float(tcp_position(q, tcp_offset)[2]))
    if lowest < TABLE_Z:
        raise ControlError(f"pose would put the arm into the table (lowest point z = {lowest:.3f} m)")
    return q


def parse_command(kind: str, payload: bytes, home: Sequence[float], tcp_offset: float) -> ManualCommand:
    if kind == "home":
        return ManualCommand("move", check_joints(list(home), tcp_offset))
    if kind == "restart_demo":
        return ManualCommand("restart_demo")
    if kind != "joints":
        raise ControlError(f"unknown command '{kind}' (use joints, home or restart_demo)")
    try:
        data = json.loads(payload or b"{}")
    except (json.JSONDecodeError, UnicodeDecodeError) as exc:
        raise ControlError(f"payload is not valid JSON: {exc}") from None
    positions = data.get("positions") if isinstance(data, dict) else None
    return ManualCommand("move", check_joints(positions, tcp_offset))
