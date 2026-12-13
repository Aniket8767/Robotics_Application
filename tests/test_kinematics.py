"""Check the UR5e kinematics against the official URDF joint chain.

The reference FK below rebuilds base_link -> tool0 exactly as robot_state_publisher
would, using the joint origins from ur_description (default_kinematics.yaml and
ur_macro.xacro). If our DH-based FK/IK disagreed with the URDF, the simulated
robot would go to the wrong place, so this test matters.
"""

import math
import random

import numpy as np

from robotics_app import ur5e_kinematics as kin


def _rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _origin(xyz, rpy):
    t = np.eye(4)
    t[:3, :3] = _rpy(*rpy)
    t[:3, 3] = xyz
    return t


def _rot_z(a):
    t = np.eye(4)
    t[:3, :3] = _rpy(0, 0, a)
    return t


# Joint origins from ur_description 4.4.1 (ur5e/default_kinematics.yaml).
URDF_JOINTS = [
    ((0, 0, 0.1625), (0, 0, 0)),
    ((0, 0, 0), (1.570796327, 0, 0)),
    ((-0.425, 0, 0), (0, 0, 0)),
    ((-0.3922, 0, 0.1333), (0, 0, 0)),
    ((0, -0.0997, -2.044881182297852e-11), (1.570796327, 0, 0)),
    ((0, 0.0996, -2.042830148012698e-11), (1.570796326589793, math.pi, math.pi)),
]


def urdf_fk(q):
    t = _origin((0, 0, 0), (0, 0, math.pi))              # base_link -> base_link_inertia
    for (xyz, rpy), angle in zip(URDF_JOINTS, q):
        t = t @ _origin(xyz, rpy) @ _rot_z(angle)
    t = t @ _origin((0, 0, 0), (0, -math.pi / 2, -math.pi / 2))  # wrist_3 -> flange
    t = t @ _origin((0, 0, 0), (math.pi / 2, 0, math.pi / 2))    # flange -> tool0
    return t


def test_dh_fk_matches_urdf_chain():
    rng = random.Random(1)
    for _ in range(200):
        q = [rng.uniform(-math.pi, math.pi) for _ in range(6)]
        assert np.allclose(kin.forward(q), urdf_fk(q), atol=1e-6)


def test_ik_round_trip_random_poses():
    rng = random.Random(2)
    for _ in range(200):
        q = [rng.uniform(-math.pi, math.pi) for _ in range(6)]
        target = kin.forward(q)
        solutions = kin.inverse(target)
        assert solutions, f"no IK solution for reachable pose q={q}"
        for sol in solutions:
            assert np.allclose(kin.forward(sol), target, atol=1e-6)


def test_tool_down_grasp_pose_is_reachable():
    home = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
    target = kin.pose_matrix((0.4, 0.2, 0.2), kin.tool_down_rotation())
    q = kin.closest_solution(target, home)
    assert q is not None
    assert np.allclose(kin.forward(q)[:3, 3], (0.4, 0.2, 0.2), atol=1e-6)
    assert np.allclose(kin.forward(q)[:3, 2], (0, 0, -1), atol=1e-6)   # tool Z points down


def test_far_away_pose_has_no_solution():
    target = kin.pose_matrix((1.5, 0.0, 0.2), kin.tool_down_rotation())
    assert kin.inverse(target) == []
