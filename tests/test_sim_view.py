"""3D view data: arm frames from the real joint angles and box tracking (no ROS needed)."""

import functools
import json

import numpy as np

from robotics_app import ur5e_kinematics as kin
from robotics_app.sim_view import SceneTracker, arm_frames, tcp_position

# Positions are sent rounded to 0.1 mm, so compare at display precision.
close = functools.partial(np.allclose, atol=1e-3)

HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
REACH = [0.6, -1.2, 1.6, -1.9, -1.5708, 0.3]


def _obj(scene, obj_id):
    return next(o for o in scene["objects"] if o["id"] == obj_id)


def test_arm_frames_start_at_base_and_end_at_tool0_from_forward_kinematics():
    frames = arm_frames(REACH)
    assert len(frames) == 7                        # base + 6 joint frames
    assert close(frames[0]["p"], [0.0, 0.0, 0.0])
    assert close(frames[-1]["p"], kin.forward(REACH)[:3, 3])
    assert close(frames[-1]["z"], kin.forward(REACH)[:3, 2])


def test_tcp_is_offset_along_the_tool_axis():
    t = kin.forward(REACH)
    assert close(tcp_position(REACH, 0.15), t[:3, 3] + 0.15 * t[:3, 2])


def test_held_box_follows_the_gripper_and_stays_where_it_was_released():
    tracker = SceneTracker(tcp_offset=0.15)
    seen = [("box_1", (0.40, 0.20, 0.03))]
    tracker.update(HOME, seen, outcomes={}, active="box_1", part_gripped=False)
    held = _obj(tracker.update(REACH, seen, {}, "box_1", part_gripped=True), "box_1")
    assert held["state"] == "held"
    assert close(held["p"], tcp_position(REACH, 0.15))

    placed = _obj(tracker.update(HOME, seen, {"box_1": "PLACED (attempts: 1)"}, None, False), "box_1")
    release = tcp_position(REACH, 0.15)
    assert placed["state"] == "placed"
    assert close(placed["p"], [release[0], release[1], 0.03])   # dropped to table height
    # the camera still reports the old spot, but the box stays where it was put down
    again = _obj(tracker.update(HOME, seen, {"box_1": "PLACED (attempts: 1)"}, None, False), "box_1")
    assert close(again["p"], placed["p"])


def test_missed_grasp_leaves_the_box_where_the_camera_sees_it():
    tracker = SceneTracker(tcp_offset=0.15)
    seen = [("box_2", (0.50, -0.15, 0.03))]
    box = _obj(tracker.update(REACH, seen, {}, "box_2", part_gripped=False), "box_2")
    assert box["state"] == "active"
    assert close(box["p"], [0.50, -0.15, 0.03])


def test_states_from_outcomes_and_boxes_without_position_are_left_out():
    tracker = SceneTracker(tcp_offset=0.15)
    seen = [("low_conf_box", (0.45, 0.0, 0.03)), ("ghost", None), ("box_3", (0.35, -0.30, 0.03)),
            ("box_4", (0.30, 0.10, 0.03))]
    outcomes = {"low_conf_box": "REJECTED - confidence 0.35", "box_3": "ABORTED - missed grasp"}
    scene = tracker.update(HOME, seen, outcomes, None, False)
    assert [o["id"] for o in scene["objects"]] == ["low_conf_box", "box_3", "box_4"]
    assert _obj(scene, "low_conf_box")["state"] == "rejected"
    assert _obj(scene, "box_3")["state"] == "aborted"
    assert _obj(scene, "box_4")["state"] == "pending"


def test_scene_is_plain_json():
    scene = SceneTracker(0.15).update(REACH, [("box_1", (0.4, 0.2, 0.03))], {}, "box_1", True)
    decoded = json.loads(json.dumps(scene))
    assert len(decoded["frames"]) == 7 and len(decoded["tcp"]) == 3


def test_scene_carries_the_current_joint_angles_for_the_control_sliders():
    scene = SceneTracker(0.15).update(REACH, [], {}, None, False)
    assert close(scene["joints"], REACH)


def test_reset_puts_moved_boxes_back_where_the_camera_sees_them():
    tracker = SceneTracker(tcp_offset=0.15)
    seen = [("box_1", (0.40, 0.20, 0.03))]
    tracker.update(REACH, seen, {}, "box_1", part_gripped=True)
    tracker.update(HOME, seen, {}, None, part_gripped=False)          # put down somewhere else
    tracker.reset()
    box = _obj(tracker.update(HOME, seen, {}, None, False), "box_1")
    assert close(box["p"], [0.40, 0.20, 0.03]) and box["state"] == "pending"
