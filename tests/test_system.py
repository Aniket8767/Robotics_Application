"""System-level tests: the real demo scenario from config/settings.yaml, end to end.

Everything is real except ROS transport and the robot controller:
  simulated camera -> TF maths -> filtering -> PickPlaceSequencer
  -> MqttGripperClient -> (in-memory MQTT) -> GripperBridge -> SimulatedGripper
The arm is a kinematic fake: each Cartesian target must have an IK solution.
"""

import json
import math
import threading
import time

import pytest

from robotics_app import ur5e_kinematics as kin
from robotics_app.detection import FilterConfig, check_reach, parse_detections, precheck, transform_point
from robotics_app.gripper_bridge import GripperBridge
from robotics_app.gripper_client import MqttGripperClient
from robotics_app.gripper_model import SimulatedGripper
from robotics_app.mqtt_client import InMemoryBroker
from robotics_app.pick_place_logic import MoveResult, Phase, PickPlaceSequencer, SequenceConfig
from robotics_app.settings import load_settings
from robotics_app.vision_scene import build_frame, camera_to_parent_quaternion

SETTINGS = load_settings()


class KinematicArm:
    """Fake arm that only 'moves' if the UR5e IK can reach the target."""

    def __init__(self, home):
        self.q = list(home)
        self.home = list(home)
        self.moves = []

    def move_home(self):
        self.q = list(self.home)
        self.moves.append("HOME")
        return MoveResult.OK

    def move_tool_to(self, xyz, yaw=0.0, abort_if=None):
        q = kin.closest_solution(kin.pose_matrix(xyz, kin.tool_down_rotation(yaw)), self.q)
        if q is None:
            return MoveResult.FAILED
        self.q = q
        self.moves.append(tuple(round(v, 3) for v in xyz))
        if abort_if and abort_if():
            return MoveResult.INTERRUPTED
        return MoveResult.OK


def accepted_targets():
    vis = SETTINGS["vision"]
    pp = SETTINGS["pick_place"]
    pose = vis["camera_pose"]
    q = camera_to_parent_quaternion(pose["roll"], pose["pitch"], pose["yaw"])
    cfg = FilterConfig(min_confidence=pp["min_confidence"], max_reach=pp["max_reach"],
                       min_radius=pp["min_radius"], tcp_offset=pp["tcp_offset"],
                       approach_height=pp["approach_height"])
    frame = build_frame(vis["objects"], vis["camera_frame"], 0.0, noise_std=0.0)
    results = {}
    for det in parse_detections(json.dumps(frame)):
        pre = precheck(det, cfg)
        if not pre.ok:
            results[det.obj_id] = pre
            continue
        base = transform_point(det.position, (pose["x"], pose["y"], pose["z"]), q)
        results[det.obj_id] = check_reach(base, cfg)
    return results


def test_demo_scene_filtering_matches_expectations():
    r = accepted_targets()
    assert [k for k, v in r.items() if v.ok] == ["box_1", "box_2", "box_3"]
    assert "confidence" in r["low_conf_box"].reason
    assert "invalid" in r["ghost"].reason
    assert "out of reach" in r["far_box"].reason


def test_home_and_place_poses_are_reachable():
    pp = SETTINGS["pick_place"]
    home_tool = kin.forward(pp["home_joints"])
    assert home_tool[2, 3] > 0.3                      # home is well above the table
    px, py, pz = pp["place_position"]
    for h in (pp["tcp_offset"], pp["tcp_offset"] + pp["approach_height"]):
        assert kin.closest_solution(kin.pose_matrix((px, py, pz + h), kin.tool_down_rotation()),
                                    pp["home_joints"]) is not None


@pytest.fixture
def gripper_system(device):
    sim = SETTINGS["gripper"]["simulation"]
    broker = InMemoryBroker()
    gripper = SimulatedGripper(device, open_time_s=0.05, close_time_s=0.06,
                               grasp_script=sim["grasp_script"])
    bridge = GripperBridge(gripper, broker.publish)
    for t in bridge.subscriptions():
        broker.subscribe(t, bridge.handle_message)
    bridge.start()
    stop = threading.Event()

    def tick():
        while not stop.is_set():
            bridge.tick()
            time.sleep(0.005)

    threading.Thread(target=tick, daemon=True).start()
    yield broker, gripper
    stop.set()


def test_complete_demo_run(gripper_system):
    """box_1 placed first try, box_2 placed after one retry, box_3 aborted safely."""
    broker, gripper = gripper_system
    pp = SETTINGS["pick_place"]
    client = MqttGripperClient(broker)
    assert client.wait_ready(2)
    arm = KinematicArm(pp["home_joints"])
    seq = SequenceConfig(place_position=tuple(pp["place_position"]), tcp_offset=pp["tcp_offset"],
                         approach_height=pp["approach_height"], lift_height=pp["lift_height"],
                         max_attempts=pp["max_attempts"], gripper_timeout_s=2.0)
    sequencer = PickPlaceSequencer(arm, client, seq)

    outcomes = {}
    for obj_id, check in accepted_targets().items():
        if check.ok:
            outcomes[obj_id] = sequencer.run(obj_id, lambda c=check: c.position_base)

    assert outcomes["box_1"].success and outcomes["box_1"].attempts == 1
    assert outcomes["box_2"].success and outcomes["box_2"].attempts == 2
    assert not outcomes["box_3"].success and outcomes["box_3"].attempts == 2
    assert sequencer.phase == Phase.ABORTED
    assert arm.moves[-1] == "HOME"
    assert gripper.read_param("CycleCounter") == 5          # every close is counted
    assert gripper.status_bits()["GripperOpen"] == 1        # left open and empty
    missed = [e for e in broker.messages("tg200/event") if e["type"] == "missed_grasp"]
    assert len(missed) == 3


def test_shutdown_interrupts_gripper_wait_quickly(device):
    """Clean shutdown: a pending gripper wait ends at once when stop is requested."""
    broker = InMemoryBroker()          # no gripper attached: a command would never finish
    stop = threading.Event()
    client = MqttGripperClient(broker, stop_event=stop)
    threading.Timer(0.2, stop.set).start()
    start = time.monotonic()
    result = client.close(timeout_s=30)
    assert time.monotonic() - start < 1.0
    assert result.value == "TIMEOUT"


def test_settings_env_override(monkeypatch):
    monkeypatch.setenv("MQTT_HOST", "broker.example")
    monkeypatch.setenv("EXIT_WHEN_DONE", "false")
    s = load_settings()
    assert s["mqtt"]["host"] == "broker.example"
    assert s["pick_place"]["exit_when_done"] is False
    assert math.isnan(s["vision"]["objects"][2]["position_camera"][0])
