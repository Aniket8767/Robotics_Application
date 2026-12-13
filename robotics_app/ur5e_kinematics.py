"""Forward and inverse kinematics for the Universal Robots UR5e.

Forward kinematics (FK): joint angles  -> position/orientation of the tool.
Inverse kinematics (IK): wanted tool pose -> joint angles.

The UR5e has a closed-form (analytic) IK with up to 8 solutions. We use the
standard Denavit-Hartenberg (DH) parameters published by Universal Robots;
they match ur_description/config/ur5e/default_kinematics.yaml.

Frames:
* `base_link` is the ROS base frame used by the URDF and by TF.
* The DH equations below use the UR controller "base" frame, which is
  `base_link` rotated 180 degrees about Z (see ur_macro.xacro).
* The DH tool frame equals the ROS `tool0` frame (flange, no TCP offset).
"""

from __future__ import annotations

import math

import numpy as np

# UR5e DH parameters (metres / radians), from Universal Robots.
D1, A2, A3, D4, D5, D6 = 0.1625, -0.425, -0.3922, 0.1333, 0.0997, 0.0996
_D = (D1, 0.0, 0.0, D4, D5, D6)
_A = (0.0, A2, A3, 0.0, 0.0, 0.0)
_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)

JOINT_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
               "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")

# Joint limits from ur_description/config/ur5e/joint_limits.yaml (elbow is +-180 deg).
JOINT_LIMITS = ((-2 * math.pi, 2 * math.pi),) * 2 + ((-math.pi, math.pi),) + ((-2 * math.pi, 2 * math.pi),) * 3

# Maximum distance from the shoulder axis the wrist can reach (approx. 0.85 m).
MAX_REACH = abs(A2) + abs(A3)

# base_link <-> DH base: rotation of 180 deg about Z (it is its own inverse).
_RZ_PI = np.diag([-1.0, -1.0, 1.0, 1.0])


def _dh(i: int, theta: float) -> np.ndarray:
    """Homogeneous transform of DH link i for joint angle theta."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(_ALPHA[i]), math.sin(_ALPHA[i])
    return np.array([[ct, -st * ca, st * sa, _A[i] * ct],
                     [st, ct * ca, -ct * sa, _A[i] * st],
                     [0.0, sa, ca, _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])


def forward(q: list[float] | tuple[float, ...]) -> np.ndarray:
    """4x4 pose of tool0 in base_link for joint angles q (6 values, radians)."""
    t = np.eye(4)
    for i in range(6):
        t = t @ _dh(i, q[i])
    return _RZ_PI @ t


def pose_matrix(xyz: tuple[float, float, float], rotation: np.ndarray) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = xyz
    return t


def tool_down_rotation(yaw: float = 0.0) -> np.ndarray:
    """Rotation for a tool pointing straight down (tool Z = -base Z), turned by yaw."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    rx_pi = np.diag([1.0, -1.0, -1.0])
    return rz @ rx_pi


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def inverse(target: np.ndarray) -> list[list[float]]:
    """All valid IK solutions (each 6 joint angles) for a tool0 pose in base_link.

    Returns an empty list if the pose is out of reach.
    """
    t = _RZ_PI @ target                 # base_link -> DH base frame
    solutions: list[list[float]] = []

    # Wrist centre (origin of frame 5) is D6 behind the flange along tool Z.
    p05 = t @ np.array([0.0, 0.0, -D6, 1.0])
    r_xy = math.hypot(p05[0], p05[1])
    if r_xy < abs(D4):
        return []                       # wrist centre too close to the base axis
    psi = math.atan2(p05[1], p05[0])
    phi = math.acos(D4 / r_xy)

    t_inv = np.linalg.inv(t)
    for theta1 in (psi + phi + math.pi / 2, psi - phi + math.pi / 2):
        s1, c1 = math.sin(theta1), math.cos(theta1)
        c5 = (t[0, 3] * s1 - t[1, 3] * c1 - D4) / D6
        if abs(c5) > 1.0 + 1e-9:
            continue
        c5 = max(-1.0, min(1.0, c5))
        for theta5 in (math.acos(c5), -math.acos(c5)):
            s5 = math.sin(theta5)
            if abs(s5) < 1e-9:
                theta6 = 0.0            # wrist singularity: any theta6 works, pick 0
            else:
                theta6 = math.atan2((-t_inv[1, 0] * s1 + t_inv[1, 1] * c1) / s5,
                                    (t_inv[0, 0] * s1 - t_inv[0, 1] * c1) / s5)
            t01 = _dh(0, theta1)
            t45 = _dh(4, theta5)
            t56 = _dh(5, theta6)
            t14 = np.linalg.inv(t01) @ t @ np.linalg.inv(t45 @ t56)
            p13 = t14 @ np.array([0.0, -D4, 0.0, 1.0]) - np.array([0.0, 0.0, 0.0, 1.0])
            dist = float(np.linalg.norm(p13[:3]))
            c3 = (dist ** 2 - A2 ** 2 - A3 ** 2) / (2 * A2 * A3)
            if abs(c3) > 1.0 + 1e-9:
                continue                # target too far for the arm
            c3 = max(-1.0, min(1.0, c3))
            for theta3 in (math.acos(c3), -math.acos(c3)):
                theta2 = -math.atan2(p13[1], -p13[0]) + math.asin(A3 * math.sin(theta3) / dist)
                t12 = _dh(1, theta2)
                t23 = _dh(2, theta3)
                t34 = np.linalg.inv(t12 @ t23) @ t14
                theta4 = math.atan2(t34[1, 0], t34[0, 0])
                q = [_wrap(a) for a in (theta1, theta2, theta3, theta4, theta5, theta6)]
                if _within_limits(q) and np.allclose(forward(q), target, atol=1e-6):
                    solutions.append(q)
    return solutions


def _within_limits(q: list[float]) -> bool:
    return all(lo <= a <= hi for a, (lo, hi) in zip(q, JOINT_LIMITS))


def closest_solution(target: np.ndarray, current: list[float],
                     elbow_up: bool = True) -> list[float] | None:
    """Pick the IK solution nearest to the current joints (smallest joint motion).

    Each joint is shifted by +-2*pi where allowed so the robot never makes a
    needless full turn. With elbow_up=True only solutions whose elbow is above
    the shoulder are used, which keeps the arm clear of the table.
    """
    best, best_cost = None, math.inf
    for q in inverse(target):
        if elbow_up and _elbow_height(q) < D1:
            continue
        q = [_nearest_equivalent(a, c, lim) for a, c, lim in zip(q, current, JOINT_LIMITS)]
        cost = sum((a - c) ** 2 for a, c in zip(q, current))
        if cost < best_cost:
            best, best_cost = q, cost
    return best


def _elbow_height(q: list[float]) -> float:
    t = _dh(0, q[0]) @ _dh(1, q[1])
    return float(t[2, 3])


def _nearest_equivalent(angle: float, reference: float, limits: tuple[float, float]) -> float:
    best = angle
    for k in (-1, 1):
        candidate = angle + k * 2 * math.pi
        if limits[0] <= candidate <= limits[1] and abs(candidate - reference) < abs(best - reference):
            best = candidate
    return best
