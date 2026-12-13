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
import os
import re
import shutil
import socket
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs" / "evidence"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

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


# Regexes that must NOT appear in a demo log (a node crashed or failed to start).
FORBIDDEN_MARKERS = [r"\[FATAL\]", r"process has died"]


def find_present_markers(log_text: str, markers: list[str]) -> list[str]:
    """Return the marker regexes that DO match somewhere in the log."""
    return [m for m in markers if re.search(m, log_text, re.MULTILINE)]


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


def docker_exe() -> str:
    """docker on PATH, or the default Docker Desktop locations on Windows."""
    found = shutil.which("docker")
    if found:
        return found
    for candidate in (Path(os.environ.get("LOCALAPPDATA", "")) / "Programs/DockerDesktop/resources/bin/docker.exe",
                      Path(r"C:/Program Files/Docker/Docker/resources/bin/docker.exe")):
        if candidate.is_file():
            return str(candidate)
    raise SystemExit("docker not found - install/start Docker Desktop")


def compose(*args: str, env_extra: dict | None = None, **kw) -> subprocess.CompletedProcess:
    exe = docker_exe()
    # docker's helpers (credential store, compose plugin) live next to docker.exe.
    env = {**os.environ, "PATH": str(Path(exe).parent) + os.pathsep + os.environ.get("PATH", ""),
           **(env_extra or {})}
    return subprocess.run([exe, "compose", *args], cwd=ROOT, env=env, **kw)


def preflight() -> bool:
    busy = find_busy_ports(PORTS)
    if busy:
        print(f"Port(s) {busy} already in use - stop the other program or edit docker-compose.yml")
        return False
    return True


def run_demo(log_path: Path, build: bool) -> int:
    """Full demo: container must exit 0 and every DEMO_MARKERS regex must be in the log."""
    if not preflight():
        return 2
    args = ["up", *(["--build"] if build else []), "--abort-on-container-exit", "--exit-code-from", "robotics"]
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", encoding="utf-8", errors="replace") as log:
        result = compose(*args, env_extra={"EXIT_WHEN_DONE": "true"}, stdout=log,
                         stderr=subprocess.STDOUT, timeout=900)
    text = ANSI.sub("", log_path.read_text(encoding="utf-8", errors="replace"))
    log_path.write_text(text, encoding="utf-8")
    missing = find_missing_markers(text, DEMO_MARKERS)
    forbidden = find_present_markers(text, FORBIDDEN_MARKERS)
    for m in missing:
        print(f"  missing marker: {m}")
    for m in forbidden:
        print(f"  forbidden marker present: {m}")
    print(f"compose exit code: {result.returncode}")
    ok = result.returncode == 0 and not missing and not forbidden
    print("DEMO PASS" if ok else "DEMO FAIL", f"(log: {log_path})")
    return 0 if ok else 1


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
    log = Path(args.log) if args.log else EVIDENCE / f"e2e-{args.mode}.log"
    if args.mode == "demo":
        return run_demo(log, build=not args.no_build)
    print(f"mode '{args.mode}' is not implemented yet")
    return 2


if __name__ == "__main__":
    sys.exit(main())
