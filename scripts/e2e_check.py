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
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs" / "evidence"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

PORTS = [1883, 9001, 8080]
CONTAINER = "robotics_app"
READY = r"All systems ready"
STOP_GRACE_S = 20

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


# Every long-running node must report a clean exit after Ctrl+C.
NODE_EXIT_MARKERS = [rf"\[{n}-\d+\]: process has finished cleanly" for n in (
    "robot_state_publisher", "ros2_control_node", "gripper_iodd_node",
    "vision_publisher_node", "pick_place_node")]

# Regexes that must NOT appear in a demo log (a node crashed or failed to start).
FORBIDDEN_MARKERS = [r"\[FATAL\]", r"process has died"]


def find_present_markers(log_text: str, markers: list[str]) -> list[str]:
    """Return the marker regexes that DO match somewhere in the log."""
    return [m for m in markers if re.search(m, log_text, re.MULTILINE)]


def find_missing_markers(log_text: str, markers: list[str]) -> list[str]:
    """Return the marker regexes that do not match anywhere in the log."""
    return [m for m in markers if not re.search(m, log_text, re.MULTILINE)]


SIGINT_LINE = r"\[entrypoint\] SIGINT received"
# Earliest sign every node process exists (used by `shutdown --early`).
NODES_STARTED = r"\[pick_place_node-\d+\]: process started"


def stopped_during_startup(log_text: str) -> bool:
    """True when the SIGINT arrived before the app reported it was ready."""
    sigint = re.search(SIGINT_LINE, log_text)
    if sigint is None:
        return False
    return re.search(READY, log_text[:sigint.start()]) is None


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


def docker(*args: str, env_extra: dict | None = None, **kw) -> subprocess.CompletedProcess:
    exe = docker_exe()
    # docker's helpers (credential store, compose plugin) live next to docker.exe.
    env = {**os.environ, "PATH": str(Path(exe).parent) + os.pathsep + os.environ.get("PATH", ""),
           **(env_extra or {})}
    return subprocess.run([exe, *args], cwd=ROOT, env=env, **kw)


def compose(*args: str, env_extra: dict | None = None, **kw) -> subprocess.CompletedProcess:
    return docker("compose", *args, env_extra=env_extra, **kw)


def container_logs() -> str:
    r = docker("logs", CONTAINER, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return ANSI.sub("", r.stdout + r.stderr)


def write_log(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")


def start_detached() -> bool:
    """Start the container in the background, kept alive after the demo."""
    r = compose("up", "-d", "--force-recreate", env_extra={"EXIT_WHEN_DONE": "false"},
                capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode != 0:
        print(r.stdout + r.stderr)
    return r.returncode == 0


def wait_for_log(pattern: str, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if re.search(pattern, container_logs()):
            return True
        time.sleep(1.0)
    return False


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
    write_log(log_path, text)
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


def run_shutdown(log_path: Path, early: bool) -> int:
    """Start the app, send SIGINT (docker compose stop) and check it stops cleanly in time."""
    if not preflight() or not start_detached():
        return 2
    if early:
        # Stop as soon as the node processes exist: controllers are still spawning.
        if not wait_for_log(NODES_STARTED, 60):
            write_log(log_path, container_logs())
            print(f"SHUTDOWN FAIL: node processes not started within 60 s (log: {log_path})")
            compose("stop", "-t", str(STOP_GRACE_S), capture_output=True)
            return 1
    elif not wait_for_log(READY, 180):
        write_log(log_path, container_logs())
        print(f"SHUTDOWN FAIL: '{READY}' not seen within 180 s (log: {log_path})")
        compose("stop", "-t", str(STOP_GRACE_S), capture_output=True)
        return 1
    start = time.monotonic()
    compose("stop", "-t", str(STOP_GRACE_S), capture_output=True)
    took = time.monotonic() - start
    text = container_logs()
    write_log(log_path, text)
    code = docker("inspect", "-f", "{{.State.ExitCode}}", CONTAINER,
                  capture_output=True, text=True).stdout.strip()
    checks = {
        f"stopped in {took:.1f} s (< {STOP_GRACE_S} s, no SIGKILL)": took < STOP_GRACE_S,
        "log contains '[entrypoint] clean shutdown complete'": "[entrypoint] clean shutdown complete" in text,
        f"container exit code {code} == 130": code == "130",
        "no crash lines ([FATAL] / process has died)": not find_present_markers(text, FORBIDDEN_MARKERS),
        "all 5 nodes finished cleanly": not find_missing_markers(text, NODE_EXIT_MARKERS),
    }
    if early:
        checks[f"SIGINT arrived before '{READY}' (really during startup)"] = stopped_during_startup(text)
    for name, ok in checks.items():
        print(f"  {'ok  ' if ok else 'FAIL'} {name}")
    ok = all(checks.values())
    print(f"SHUTDOWN {'PASS' if ok else 'FAIL'} (stopped in {took:.1f} s, log: {log_path})")
    return 0 if ok else 1


# (name, publish topic, payload or None, listen topic, check(message) -> bool)
EDGE_CASES = [
    ("CmdClose+CmdOpen both 1 rejected", "tg200/pd/out", '{"CmdClose":1,"CmdOpen":1,"seq":900}',
     "tg200/event", lambda m: m.get("type") == "command_rejected" and m.get("cmd_seq") == 900),
    ("CycleCounter (ro) write rejected", "tg200/param/CycleCounter/set", '{"value":0,"request_id":"t1"}',
     "tg200/param/response", lambda m: m.get("request_id") == "t1" and m.get("ok") is False
     and "read-only" in m.get("error", "")),
    ("GrippingForce set by index 64", "tg200/param/64/set", '{"value":80,"request_id":"t2"}',
     "tg200/param/response", lambda m: m.get("request_id") == "t2" and m.get("ok") is True
     and m.get("name") == "GrippingForce" and m.get("value") == 80),
    ("GrippingForce 300 out of range", "tg200/param/GrippingForce/set", '{"value":300,"request_id":"t3"}',
     "tg200/param/response", lambda m: m.get("request_id") == "t3" and m.get("ok") is False
     and "out of range" in m.get("error", "")),
    ("SystemCommand 130 restores default 50", "tg200/system_command", '{"value":130}',
     "tg200/param/GrippingForce", lambda m: m.get("value") == 50),
    ("device/info layout parsed from IODD", "", None,
     "tg200/device/info", lambda m: m["process_data_in"]["GripperClosed"]["bit_offset"] == 2
     and m["parameters"]["CycleCounter"]["access"] == "ro"),
]


def mqtt_exchange(pub_topic: str, payload: str | None, sub_topic: str, listen_s: float = 4.0) -> list[dict]:
    """Subscribe inside the container, publish once, return every JSON message received."""
    exe = docker_exe()
    sub = subprocess.Popen([exe, "exec", CONTAINER, "mosquitto_sub", "-t", sub_topic, "-W", str(int(listen_s))],
                           stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, encoding="utf-8")
    time.sleep(1.0)                          # let the subscription become active
    if payload is not None:
        docker("exec", CONTAINER, "mosquitto_pub", "-t", pub_topic, "-m", payload, capture_output=True)
    out, _ = sub.communicate(timeout=listen_s + 10)
    messages = []
    for line in out.splitlines():
        try:
            messages.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return messages


def run_edge(log_path: Path) -> int:
    """Live MQTT edge cases against the running container."""
    if not preflight() or not start_detached():
        return 2
    lines, ok_all = [], True
    try:
        if not wait_for_log(r"ABORT box_3", 300):   # demo finished: nothing else is commanding the gripper
            print("EDGE FAIL: demo did not finish")
            return 1
        for i, (name, pub, payload, listen, check) in enumerate(EDGE_CASES, 1):
            messages = mqtt_exchange(pub, payload, listen)
            ok = any(_safe(check, m) for m in messages)
            ok_all &= ok
            print(f"EDGE {i} {'PASS' if ok else 'FAIL'}  {name}")
            lines += [f"## EDGE {i}: {name} -> {'PASS' if ok else 'FAIL'}",
                      f"publish {pub or '(none)'} {payload or ''}", f"listen  {listen}",
                      *[f"  recv {json.dumps(m)}" for m in messages], ""]
    finally:
        compose("stop", "-t", str(STOP_GRACE_S), capture_output=True)
        write_log(log_path, "\n".join(lines))
    print(f"EDGE {'PASS' if ok_all else 'FAIL'} (log: {log_path})")
    return 0 if ok_all else 1


def _safe(check, message) -> bool:
    try:
        return bool(check(message))
    except (KeyError, TypeError, AttributeError):
        return False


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
    if args.mode == "shutdown":
        return run_shutdown(log, early=args.early)
    if args.mode == "edge":
        return run_edge(log)
    return 2


if __name__ == "__main__":
    sys.exit(main())
