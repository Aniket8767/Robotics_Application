"""Manual control commands from the dashboard: parsing and safety checks (no ROS needed)."""

import pytest

from robotics_app.manual_control import ControlError, parse_command

HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
REACH = [1.0, -1.2, 1.4, -1.8, -1.5708, 0.0]


def _parse(kind, payload):
    return parse_command(kind, payload, home=HOME, tcp_offset=0.15)


def test_joint_move_with_six_values_is_accepted():
    cmd = _parse("joints", b'{"positions": [1.0, -1.2, 1.4, -1.8, -1.5708, 0.0]}')
    assert cmd.kind == "move"
    assert cmd.positions == REACH


def test_home_uses_the_configured_home_pose():
    cmd = _parse("home", b"")
    assert cmd.kind == "move" and cmd.positions == HOME


def test_restart_demo():
    assert _parse("restart_demo", b"{}").kind == "restart_demo"


@pytest.mark.parametrize("payload, reason", [
    (b"not json", "JSON"),
    (b'{"positions": [1, 2, 3]}', "6 joint values"),
    (b'{"positions": [1, 2, 3, 4, 5, "x"]}', "6 joint values"),
    (b'{"positions": [NaN, -1.2, 1.4, -1.8, -1.5708, 0.0]}', "6 joint values"),
    (b'{"positions": [0.0, -1.2, 3.5, -1.8, -1.5708, 0.0]}', "elbow_joint"),      # elbow limit is +-pi
])
def test_bad_joint_commands_are_rejected_with_a_reason(payload, reason):
    with pytest.raises(ControlError, match=reason):
        _parse("joints", payload)


def test_pose_that_puts_the_arm_into_the_table_is_rejected():
    # shoulder_lift +0.5 rad tips the upper arm below the base plane
    with pytest.raises(ControlError, match="table"):
        _parse("joints", b'{"positions": [0.0, 0.5, 0.0, -1.5708, -1.5708, 0.0]}')


def test_home_and_demo_like_poses_pass_the_table_check():
    _parse("joints", b'{"positions": [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]}')
    _parse("joints", b'{"positions": [1.0, -1.2, 1.4, -1.8, -1.5708, 0.0]}')


def test_unknown_command_is_rejected():
    with pytest.raises(ControlError, match="unknown"):
        _parse("dance", b"{}")
