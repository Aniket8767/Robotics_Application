"""Gripper: simulated device, MQTT bridge and the orchestrator's MQTT client."""

import threading
import time

import pytest

from robotics_app.gripper_bridge import GripperBridge
from robotics_app.gripper_client import GripResult, MqttGripperClient
from robotics_app.gripper_model import GripperState, SimulatedGripper
from robotics_app.iodd_parser import AccessDeniedError
from robotics_app.mqtt_client import InMemoryBroker


def make_gripper(device, clock, script=()):
    return SimulatedGripper(device, open_time_s=0.8, close_time_s=1.0,
                            grasp_script=script, clock=clock)


def cmd(device, **bits):
    """Encode a command byte using the IODD layout (no hardcoded bit numbers)."""
    return device.process_data_out.encode(bits)


# --------------------------------------------------------------------------- #
# Simulated device
# --------------------------------------------------------------------------- #
def test_starts_open(device, clock):
    g = make_gripper(device, clock)
    assert g.status_bits() == {"PartGripped": 0, "GripperOpen": 1, "GripperClosed": 0}


def test_closing_delay_before_status_bits(device, clock):
    g = make_gripper(device, clock, script=[True])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(0.3)
    g.update()
    assert g.state == GripperState.CLOSING
    assert g.status_bits() == {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 0}
    clock.advance(0.5)                          # part sits at 35 % opening -> 0.65 s travel
    g.update()
    assert g.status_bits()["PartGripped"] == 1


def test_opening_delay_before_status_bits(device, clock):
    g = make_gripper(device, clock, script=[False])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(1.1)
    g.update()
    assert g.state == GripperState.CLOSED
    g.apply_command(cmd(device, CmdOpen=1))
    clock.advance(0.5)
    g.update()
    assert g.status_bits()["GripperOpen"] == 0          # still travelling
    clock.advance(0.35)
    g.update()
    assert g.status_bits()["GripperOpen"] == 1


def test_successful_grip(device, clock):
    g = make_gripper(device, clock, script=[True])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(2.0)
    g.update()
    assert g.status_bits() == {"PartGripped": 1, "GripperOpen": 0, "GripperClosed": 0}


def test_missed_grasp_closes_fully_without_part(device, clock):
    g = make_gripper(device, clock, script=[False])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(2.0)
    g.update()
    assert g.status_bits() == {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 1}


def test_simultaneous_open_and_close_is_rejected_and_part_kept(device, clock):
    g = make_gripper(device, clock, script=[True])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(2.0)
    g.update()
    result = g.apply_command(cmd(device, CmdClose=1, CmdOpen=1))
    assert not result.accepted and "both 1" in result.reason
    clock.advance(2.0)
    g.update()
    assert g.state == GripperState.GRIPPING           # part not dropped


def test_conflict_during_travel_stops_motion(device, clock):
    g = make_gripper(device, clock)
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(0.2)
    assert not g.apply_command(cmd(device, CmdClose=1, CmdOpen=1)).accepted
    position = g.position
    clock.advance(1.0)
    g.update()
    assert g.position == position and g.state == GripperState.STOPPED


def test_cycle_counter_counts_and_is_read_only(device, clock):
    g = make_gripper(device, clock, script=[True, False])
    for _ in range(2):
        g.apply_command(cmd(device, CmdClose=1))
        clock.advance(2.0)
        g.update()
        g.apply_command(cmd(device, CmdOpen=1))
        clock.advance(2.0)
        g.update()
    assert g.read_param("CycleCounter") == 2
    with pytest.raises(AccessDeniedError):
        g.write_param("CycleCounter", 0)
    with pytest.raises(AccessDeniedError):
        g.write_param(65, 0)
    assert g.read_param(65) == 2


def test_gripping_force_update_and_factory_reset(device, clock):
    g = make_gripper(device, clock)
    assert g.read_param("GrippingForce") == 50
    assert g.write_param(64, 80) == 80
    assert g.read_param("GrippingForce") == 80
    with pytest.raises(ValueError):
        g.write_param("GrippingForce", 300)
    g.system_command(130)
    assert g.read_param("GrippingForce") == 50
    with pytest.raises(ValueError):
        g.system_command(99)


def test_part_slip_becomes_missed_grip(device, clock):
    g = make_gripper(device, clock, script=[True])
    g.apply_command(cmd(device, CmdClose=1))
    clock.advance(2.0)
    g.update()
    assert g.drop_part()
    clock.advance(1.0)
    g.update()
    assert g.status_bits() == {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 1}
    assert g.read_param("CycleCounter") == 1          # a slip is not a new cycle


# --------------------------------------------------------------------------- #
# MQTT bridge + client, through an in-memory broker (real threads, real time)
# --------------------------------------------------------------------------- #
@pytest.fixture
def system(device):
    broker = InMemoryBroker()
    gripper = SimulatedGripper(device, open_time_s=0.15, close_time_s=0.2)
    bridge = GripperBridge(gripper, broker.publish)
    for topic in bridge.subscriptions():
        broker.subscribe(topic, bridge.handle_message)
    bridge.start()
    stop = threading.Event()

    def ticker():
        while not stop.is_set():
            bridge.tick()
            time.sleep(0.01)

    thread = threading.Thread(target=ticker, daemon=True)
    thread.start()
    client = MqttGripperClient(broker)
    yield broker, gripper, client
    stop.set()
    thread.join(1)


def test_mqtt_close_success(system):
    broker, gripper, client = system
    gripper.queue_grasp_outcomes([True])
    assert client.close(timeout_s=2) == GripResult.GRIPPED
    assert client.part_gripped()


def test_mqtt_missed_grasp_and_event(system):
    broker, gripper, client = system
    gripper.queue_grasp_outcomes([False])
    assert client.close(timeout_s=2) == GripResult.MISSED
    assert any(e["type"] == "missed_grasp" for e in broker.messages("tg200/event"))
    assert client.open(timeout_s=2)


def test_mqtt_conflicting_command_rejected(system):
    broker, gripper, client = system
    broker.publish("tg200/pd/out", {"CmdClose": 1, "CmdOpen": 1, "seq": 42})
    events = broker.messages("tg200/event")
    assert events[-1]["type"] == "command_rejected" and events[-1]["cmd_seq"] == 42
    assert gripper.state == GripperState.OPEN


def test_mqtt_parameter_access(system):
    broker, gripper, client = system
    ok = client.set_parameter("GrippingForce", 75)
    assert ok["ok"] and ok["value"] == 75 and ok["index"] == 64
    denied = client.set_parameter("CycleCounter", 0)
    assert not denied["ok"] and "read-only" in denied["error"]
    broker.publish("tg200/param/65/set", {"value": 123, "request_id": "r1"})
    assert broker.messages("tg200/param/response")[-1]["ok"] is False
    assert gripper.read_param("CycleCounter") == 0


def test_mqtt_bad_payloads_do_not_crash(system):
    broker, gripper, client = system
    broker.publish("tg200/pd/out", "not json")
    broker.publish("tg200/pd/out", {"CmdExplode": 1})
    broker.publish("tg200/param/Unknown/set", {"value": 1})
    types = [e["type"] for e in broker.messages("tg200/event")]
    assert types.count("bad_payload") == 2
    assert client.close(timeout_s=2) == GripResult.GRIPPED   # still working


def test_mqtt_status_retained_with_layout(system):
    broker, gripper, client = system
    info = broker.messages("tg200/device/info")[-1]
    assert info["process_data_in"]["GripperClosed"]["bit_offset"] == 2
    assert info["parameters"]["CycleCounter"]["access"] == "ro"
    assert "tg200/pd/in" in broker.retained
