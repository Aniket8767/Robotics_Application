"""Unit tests for the pure helpers of scripts/e2e_check.py (no Docker needed)."""

import importlib.util
import socket
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("e2e_check", ROOT / "scripts" / "e2e_check.py")
e2e = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(e2e)


def test_all_markers_found_in_sample_log():
    sample = "\n".join([
        "[INFO] [gripper_iodd_node]: Loaded IODD TwoGrip-TG200-IODD1.1.xml: TwoGrip TG-200",
        "  ProcessDataOut (8 bit): CmdClose=bit0, CmdOpen=bit1",
        "  ProcessDataIn (8 bit): PartGripped=bit0, GripperOpen=bit1, GripperClosed=bit2",
        "Set GrippingForce (index 64) -> OK value=60",
        "Write to CycleCounter correctly rejected: read-only",
        "MISSED GRASP on box_2: GripperClosed=1 but PartGripped=0",
        " box_1          PLACED (attempts: 1)",
        " low_conf_box   REJECTED - confidence 0.35 below threshold 0.70",
        " ghost          REJECTED - camera marked detection as invalid",
        " far_box        REJECTED - out of reach: grasp point is 1.393 m",
        " box_2          PLACED (attempts: 2)",
        " box_3          ABORTED - missed grasp - giving up after 2 attempts",
        " Gripper CycleCounter: 5   GrippingForce: 60",
        "[entrypoint] finished (exit code 0)",
    ])
    assert e2e.find_missing_markers(sample, e2e.DEMO_MARKERS) == []


def test_missing_marker_is_reported():
    assert e2e.find_missing_markers("box_1  PLACED (attempts: 2)", [r"box_1\s+PLACED \(attempts: 1\)"]) \
        == [r"box_1\s+PLACED \(attempts: 1\)"]


def test_find_busy_ports_reports_bound_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    s.listen(1)
    busy = s.getsockname()[1]
    try:
        assert e2e.find_busy_ports([busy]) == [busy]
    finally:
        s.close()
    assert e2e.find_busy_ports([busy]) == []


def test_forbidden_markers_detect_crash_lines():
    log = ("[gripper_iodd_node-5] [FATAL] [gripper_iodd_node]: RCLError: failed to initialize wait set\n"
           "[ERROR] [gripper_iodd_node-5]: process has died [pid 37, exit code 1]\n")
    assert e2e.find_present_markers(log, e2e.FORBIDDEN_MARKERS) == e2e.FORBIDDEN_MARKERS
    assert e2e.find_present_markers("[INFO] all good\n", e2e.FORBIDDEN_MARKERS) == []


def test_node_exit_markers_require_every_node():
    nodes = ["robot_state_publisher", "ros2_control_node", "gripper_iodd_node",
             "vision_publisher_node", "pick_place_node"]
    log = "\n".join(f"[INFO] [{n}-{i}]: process has finished cleanly [pid {30 + i}]"
                    for i, n in enumerate(nodes, 1))
    assert e2e.find_missing_markers(log, e2e.NODE_EXIT_MARKERS) == []
    without_pick_place = log.rsplit("\n", 1)[0]
    assert len(e2e.find_missing_markers(without_pick_place, e2e.NODE_EXIT_MARKERS)) == 1


def test_stopped_during_startup_only_when_ready_comes_after_sigint():
    sigint = "[entrypoint] SIGINT received - stopping ROS 2 nodes, web UI and MQTT broker ..."
    ready = "[pick_place_node-7] [INFO] [pick_place_node]: All systems ready - starting pick-and-place"
    assert e2e.stopped_during_startup("\n".join(["[INFO] spawner started", sigint]))
    assert not e2e.stopped_during_startup("\n".join([ready, sigint]))
    assert not e2e.stopped_during_startup(ready)          # no SIGINT at all
