"""Data for the 3D robot view in the web dashboard (pure Python, no ROS).

pick_place_node calls SceneTracker.update() about 15 times per second with the
REAL joint angles from /joint_states and publishes the result on MQTT
(`robot/sim/scene`). The browser only draws what it receives:

* `frames`  - origin and axes of the base and of the 6 joint frames, in base_link,
              computed with the same UR5e kinematics the arm uses (ur5e_kinematics).
* `tcp`     - grasp point: tool0 + tcp_offset along the tool Z axis.
* `objects` - every box with a known position and its state:
              pending | active | held | placed | rejected | aborted.

The simulated camera keeps reporting a box at its original spot, even after
the arm has moved it. So the tracker remembers where a box was put down and
shows it there, at the table height the camera measured.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from . import ur5e_kinematics as kin

Position = Optional[Sequence[float]]


def _vec(v) -> list[float]:
    return [round(float(x), 4) for x in v]


def arm_frames(q: Sequence[float]) -> list[dict]:
    """Base frame + the frame after each of the 6 joints, in base_link (last one is tool0)."""
    t = np.eye(4)
    frames = []
    for i in range(7):
        if i > 0:
            t = t @ kin._dh(i - 1, q[i - 1])
        w = kin._RZ_PI @ t
        frames.append({"p": _vec(w[:3, 3]), "x": _vec(w[:3, 0]), "y": _vec(w[:3, 1]), "z": _vec(w[:3, 2])})
    return frames


def tcp_position(q: Sequence[float], tcp_offset: float) -> np.ndarray:
    t = kin.forward(q)
    return t[:3, 3] + tcp_offset * t[:3, 2]


def _state_from_outcome(outcome: str) -> Optional[str]:
    for prefix, state in (("PLACED", "placed"), ("REJECTED", "rejected"), ("ABORTED", "aborted")):
        if outcome.startswith(prefix):
            return state
    return None


class SceneTracker:
    def __init__(self, tcp_offset: float):
        self.tcp_offset = tcp_offset
        self._held: Optional[str] = None
        self._held_at: Optional[np.ndarray] = None
        self._put_down: dict[str, list[float]] = {}     # id -> position where it was released

    def reset(self) -> None:
        """Forget where boxes were put down (used when the demo is restarted)."""
        self._held = None
        self._held_at = None
        self._put_down.clear()

    def update(self, q: Sequence[float], seen: list[tuple[str, Position]], outcomes: dict[str, str],
               active: Optional[str], part_gripped: bool) -> dict:
        """Build one scene message. `seen` = (id, base_link position or None) from the camera."""
        tcp = tcp_position(q, self.tcp_offset)
        camera = {obj_id: p for obj_id, p in seen}
        holding = active if part_gripped else None

        if self._held is not None and self._held != holding and self._held_at is not None:
            table_z = camera.get(self._held, (0.0, 0.0, float(self._held_at[2])))[2]
            self._put_down[self._held] = [float(self._held_at[0]), float(self._held_at[1]), float(table_z)]
        self._held = holding
        self._held_at = tcp if holding else None

        objects = []
        for obj_id, p in seen:
            if obj_id == holding:
                objects.append({"id": obj_id, "p": _vec(tcp), "state": "held"})
                continue
            p = self._put_down.get(obj_id, p)
            if p is None or not np.all(np.isfinite(p)):
                continue
            state = _state_from_outcome(outcomes.get(obj_id, "")) or ("active" if obj_id == active else "pending")
            objects.append({"id": obj_id, "p": _vec(p), "state": state})
        return {"joints": _vec(q), "frames": arm_frames(q), "tcp": _vec(tcp), "objects": objects}
