#!/usr/bin/env python3
"""Run all unit tests and print a PASS/FAIL table for the 15 required scenarios.

Usage (from the project folder):
    python scripts/run_tests.py
Works on Windows/Linux without ROS (needs: pip install -r requirements.txt),
and inside the Docker image.
"""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

SCENARIOS = [
    ("1. Successful object detection", ["test_vision.py::test_successful_detection_passes_all_checks",
                                        "test_system.py::test_demo_scene_filtering_matches_expectations"]),
    ("2. Low-confidence detection", ["test_vision.py::test_low_confidence_is_rejected"]),
    ("3. Invalid object position", ["test_vision.py::test_nan_or_missing_position_is_rejected",
                                    "test_vision.py::test_invalid_flag_is_rejected",
                                    "test_vision.py::test_object_below_table_is_rejected"]),
    ("4. Object outside robot reach", ["test_vision.py::test_object_outside_reach_is_rejected",
                                       "test_kinematics.py::test_far_away_pose_has_no_solution"]),
    ("5. Successful gripping", ["test_gripper.py::test_successful_grip",
                                "test_gripper.py::test_mqtt_close_success"]),
    ("6. Missed grasp", ["test_gripper.py::test_missed_grasp_closes_fully_without_part",
                         "test_gripper.py::test_mqtt_missed_grasp_and_event",
                         "test_pick_place.py::test_missed_grasp_never_lifts_or_goes_to_place",
                         "test_pick_place.py::test_part_lost_during_lift_stops_and_retries",
                         "test_pick_place.py::test_part_lost_during_transfer_to_place"]),
    ("7. Retry after missed grasp", ["test_pick_place.py::test_missed_grasp_then_retry_succeeds"]),
    ("8. Retry failure and safe abort", ["test_pick_place.py::test_retry_failure_aborts_safely",
                                         "test_pick_place.py::test_abort_while_holding_keeps_part"]),
    ("9. Simultaneous Open and Close", ["test_gripper.py::test_simultaneous_open_and_close_is_rejected_and_part_kept",
                                        "test_gripper.py::test_conflict_during_travel_stops_motion",
                                        "test_gripper.py::test_mqtt_conflicting_command_rejected"]),
    ("10. Gripper opening delay", ["test_gripper.py::test_opening_delay_before_status_bits"]),
    ("11. Gripper closing delay", ["test_gripper.py::test_closing_delay_before_status_bits"]),
    ("12. Updating GrippingForce", ["test_gripper.py::test_gripping_force_update_and_factory_reset",
                                    "test_gripper.py::test_mqtt_parameter_access"]),
    ("13. Modifying CycleCounter (ro)", ["test_iodd_parser.py::test_cycle_counter_is_read_only",
                                         "test_gripper.py::test_cycle_counter_counts_and_is_read_only"]),
    ("14. Complete pick-and-place cycle", ["test_pick_place.py::test_complete_successful_cycle_order",
                                           "test_system.py::test_complete_demo_run"]),
    ("15. Clean shutdown", ["test_pick_place.py::test_shutdown_request_stops_without_new_motion",
                            "test_system.py::test_shutdown_interrupts_gripper_wait_quickly",
                            "test_pick_place.py::test_motion_stopped_by_shutdown_reports_shutdown_not_motion_failure",
                            "test_ros_helpers.py::test_rcl_shutdown_error_after_sigint_exits_0_and_leaves_a_trace",
                            "test_ros_helpers.py::test_real_bug_raised_during_shutdown_is_still_fatal"]),
]


class Collector:
    def __init__(self):
        self.outcomes = {}

    def pytest_runtest_logreport(self, report):
        key = report.nodeid.split("tests/")[-1]
        if report.when == "call" or (report.when == "setup" and report.outcome != "passed"):
            self.outcomes[key] = report.outcome


def main() -> int:
    collector = Collector()
    code = pytest.main([str(ROOT / "tests"), "-q", "-p", "no:cacheprovider"], plugins=[collector])
    print("\n" + "=" * 72)
    print(" REQUIRED TEST SCENARIOS")
    print("=" * 72)
    all_ok = True
    for title, tests in SCENARIOS:
        results = [collector.outcomes.get(t, "missing") for t in tests]
        ok = all(r == "passed" for r in results)
        all_ok &= ok
        print(f" {'PASS' if ok else 'FAIL'}  {title}  ({len(tests)} test{'s' if len(tests) > 1 else ''})")
        for t, r in zip(tests, results):
            if r != "passed":
                print(f"         -> {t}: {r}")
    total = len(collector.outcomes)
    passed = sum(1 for r in collector.outcomes.values() if r == "passed")
    print("-" * 72)
    print(f" All unit tests: {passed}/{total} passed")
    print("=" * 72)
    return 0 if all_ok and code == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
