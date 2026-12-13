"""Gripper client used by the pick-and-place node (it plays the "PLC" role).

It sends ProcessDataOut commands over MQTT and waits for the ProcessDataIn
status published by the gripper node. Every command carries a sequence
number; the gripper echoes it in its status, so we never mistake an old
status message for the answer to a new command.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from enum import Enum
from typing import Any


class GripResult(str, Enum):
    GRIPPED = "GRIPPED"     # PartGripped = 1
    MISSED = "MISSED"       # GripperClosed = 1 and PartGripped = 0
    REJECTED = "REJECTED"   # gripper refused the command
    TIMEOUT = "TIMEOUT"     # no final status in time (gripper/broker problem)


class MqttGripperClient:
    def __init__(self, mqtt, prefix: str = "tg200", logger: logging.Logger | None = None,
                 stop_event: threading.Event | None = None):
        self.mqtt = mqtt
        self.stop_event = stop_event or threading.Event()
        self.prefix = prefix.rstrip("/")
        self.log = logger or logging.getLogger("gripper_client")
        self._cond = threading.Condition()
        self._status: dict[str, Any] | None = None
        self._rejected: set[int] = set()
        self._responses: dict[str, dict] = {}
        # Start from a time-based number so a restarted client never reuses old seq values.
        self._seq = int(time.time() * 1000) % 1_000_000_000
        mqtt.subscribe(f"{self.prefix}/pd/in", self._on_status)
        mqtt.subscribe(f"{self.prefix}/event", self._on_event)
        mqtt.subscribe(f"{self.prefix}/param/response", self._on_response)

    # --- incoming -------------------------------------------------------- #
    def _on_status(self, topic: str, payload: bytes) -> None:
        with self._cond:
            self._status = json.loads(payload)
            self._cond.notify_all()

    def _on_event(self, topic: str, payload: bytes) -> None:
        event = json.loads(payload)
        if event.get("type") == "command_rejected" and event.get("cmd_seq") is not None:
            with self._cond:
                self._rejected.add(int(event["cmd_seq"]))
                self._cond.notify_all()

    def _on_response(self, topic: str, payload: bytes) -> None:
        response = json.loads(payload)
        with self._cond:
            if response.get("request_id"):
                self._responses[response["request_id"]] = response
                self._cond.notify_all()

    # --- helpers --------------------------------------------------------- #
    @property
    def status(self) -> dict[str, Any] | None:
        with self._cond:
            return dict(self._status) if self._status else None

    def part_gripped(self) -> bool:
        s = self.status
        return bool(s and s["bits"].get("PartGripped"))

    def _wait_for(self, predicate, timeout_s: float) -> bool:
        """Condition wait in short slices so a shutdown request ends it quickly.

        Must be called with self._cond held.
        """
        deadline = time.monotonic() + timeout_s
        while not predicate():
            remaining = deadline - time.monotonic()
            if remaining <= 0 or self.stop_event.is_set():
                return False
            self._cond.wait(min(0.1, remaining))
        return True

    def wait_ready(self, timeout_s: float) -> bool:
        with self._cond:
            return self._wait_for(lambda: self._status is not None, timeout_s)

    def _send(self, close: int, open_: int) -> int:
        self._seq += 1
        self.mqtt.publish(f"{self.prefix}/pd/out", {"CmdClose": close, "CmdOpen": open_, "seq": self._seq})
        return self._seq

    def _wait_settled(self, seq: int, done, timeout_s: float) -> dict | str:
        def finished():
            if seq in self._rejected:
                return True
            s = self._status
            return bool(s and s.get("cmd_seq") == seq and not s.get("moving") and done(s["bits"]))

        with self._cond:
            if not self._wait_for(finished, timeout_s):
                return "timeout"
            if seq in self._rejected:
                return "rejected"
            return dict(self._status)

    # --- commands -------------------------------------------------------- #
    def close(self, timeout_s: float = 5.0) -> GripResult:
        seq = self._send(close=1, open_=0)
        result = self._wait_settled(seq, lambda b: b.get("PartGripped") or b.get("GripperClosed"), timeout_s)
        if result == "timeout":
            return GripResult.TIMEOUT
        if result == "rejected":
            return GripResult.REJECTED
        return GripResult.GRIPPED if result["bits"].get("PartGripped") else GripResult.MISSED

    def open(self, timeout_s: float = 5.0) -> bool:
        seq = self._send(close=0, open_=1)
        result = self._wait_settled(seq, lambda b: b.get("GripperOpen"), timeout_s)
        return isinstance(result, dict)

    def set_parameter(self, name: str, value: int, timeout_s: float = 3.0) -> dict:
        request_id = f"pp-{time.monotonic_ns()}"
        self.mqtt.publish(f"{self.prefix}/param/{name}/set", {"value": value, "request_id": request_id})
        with self._cond:
            if not self._wait_for(lambda: request_id in self._responses, timeout_s):
                return {"ok": False, "error": "timeout"}
            return self._responses.pop(request_id)
