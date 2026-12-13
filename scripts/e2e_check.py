#!/usr/bin/env python3
"""End-to-end checks of the Docker application (run on the host, needs Docker).

    python scripts/e2e_check.py demo      [--no-build] [--log PATH]
    python scripts/e2e_check.py shutdown  [--early]    [--log PATH]
    python scripts/e2e_check.py edge                   [--log PATH]

demo     : full demo run; the container must exit 0 and the log must contain DEMO_MARKERS
shutdown : start, then stop with SIGINT; must stop in < 20 s with "clean shutdown complete"
edge     : live MQTT edge cases inside the running container (mosquitto_pub / mosquitto_sub)

Only the Python standard library is used, so it runs with any Python 3 on Windows or Linux.
"""

from __future__ import annotations

import argparse
import re
import socket
import sys

PORTS = [1883, 9001, 8080]

# Regexes that must all appear in the log of a successful demo run.
DEMO_MARKERS = [
    r"Loaded IODD TwoGrip-TG200-IODD1\.1\.xml",
    r"ProcessDataOut \(8 bit\): CmdClose=bit0, CmdOpen=bit1",
    r"ProcessDataIn \(8 bit\): PartGripped=bit0, GripperOpen=bit1, GripperClosed=bit2",
    r"Set GrippingForce \(index 64\) -> OK value=60",
    r"Write to CycleCounter correctly rejected",
    r"MISSED GRASP on box_2",
    r"box_1\s+PLACED \(attempts: 1\)",
    r"low_conf_box\s+REJECTED - confidence",
    r"ghost\s+REJECTED - camera marked detection as invalid",
    r"far_box\s+REJECTED - out of reach",
    r"box_2\s+PLACED \(attempts: 2\)",
    r"box_3\s+ABORTED - missed grasp - giving up after 2 attempts",
    r"Gripper CycleCounter: 5\s+GrippingForce: 60",
    r"\[entrypoint\] finished \(exit code 0\)",
]


def find_missing_markers(log_text: str, markers: list[str]) -> list[str]:
    """Return the marker regexes that do not match anywhere in the log."""
    return [m for m in markers if not re.search(m, log_text, re.MULTILINE)]


def find_busy_ports(ports: list[int], host: str = "127.0.0.1") -> list[int]:
    """Return the ports that cannot be bound on the host (already used by something)."""
    busy = []
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind((host, port))
            except OSError:
                busy.append(port)
    return busy


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)
    demo = sub.add_parser("demo")
    demo.add_argument("--no-build", action="store_true")
    demo.add_argument("--log")
    shutdown = sub.add_parser("shutdown")
    shutdown.add_argument("--early", action="store_true")
    shutdown.add_argument("--log")
    edge = sub.add_parser("edge")
    edge.add_argument("--log")
    args = parser.parse_args()
    print(f"mode '{args.mode}' is not implemented yet")
    return 2


if __name__ == "__main__":
    sys.exit(main())
