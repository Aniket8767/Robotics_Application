"""Bridge between MQTT messages and the (simulated) gripper.

The bridge knows the topic layout and the JSON payload format. It does not
open any network connection itself: it receives (topic, payload) pairs and
calls a `publish` function. That keeps it easy to test without a broker.
The ROS node `gripper_iodd_node` connects it to a real Mosquitto broker.

Topic layout (prefix defaults to "tg200"), see docs/mqtt_topics.md:

  IN   <p>/pd/out                      {"CmdClose":1,"CmdOpen":0,"seq":7}  or {"raw":1,"seq":7}
  IN   <p>/param/<name|index>/set      {"value":70,"request_id":"abc"}     or 70
  IN   <p>/param/<name|index>/get      {"request_id":"abc"}                 (payload optional)
  IN   <p>/system_command              {"value":130}
  IN   <p>/sim/grasp_outcomes          [true,false]       (simulation only)
  IN   <p>/sim/drop_part               {}                 (simulation only)
  OUT  <p>/pd/in            (retained) status bits + state
  OUT  <p>/param/<Name>     (retained) current parameter value
  OUT  <p>/param/response              result of every get/set
  OUT  <p>/event                       missed_grasp, command_rejected, ...
  OUT  <p>/device/info      (retained) identity + bit layout read from the IODD
"""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Any, Callable

from .gripper_model import GripperState, SimulatedGripper
from .iodd_parser import AccessDeniedError

PublishFn = Callable[[str, Any, bool], None]   # (topic, payload, retain)


class GripperBridge:
    def __init__(self, gripper: SimulatedGripper, publish: PublishFn,
                 prefix: str = "tg200", logger: logging.Logger | None = None):
        self.gripper = gripper
        self.publish = publish
        self.prefix = prefix.rstrip("/")
        self.log = logger or logging.getLogger("gripper_bridge")
        self.cmd_seq = 0
        self._last_status: dict | None = None
        self._last_state = gripper.state
        # MQTT callbacks (paho thread) and tick() (ROS timer) may run at the same time.
        self._lock = threading.RLock()

    # ------------------------------------------------------------------ #
    def topic(self, suffix: str) -> str:
        return f"{self.prefix}/{suffix}"

    def subscriptions(self) -> list[str]:
        return [self.topic("pd/out"), self.topic("param/+/set"), self.topic("param/+/get"),
                self.topic("system_command"), self.topic("sim/#")]

    def start(self) -> None:
        """Publish retained device info, all parameters and the first status."""
        dev = self.gripper.device
        self.publish(self.topic("device/info"), {
            "vendor": dev.vendor_name, "vendor_id": dev.vendor_id, "device_id": dev.device_id,
            "product": dev.product_name, "product_id": dev.product_id,
            "process_data_out": {n: {"bit_offset": f.bit_offset, "subindex": f.subindex, "label": f.label}
                                 for n, f in dev.process_data_out.fields.items()},
            "process_data_in": {n: {"bit_offset": f.bit_offset, "subindex": f.subindex, "label": f.label}
                                for n, f in dev.process_data_in.fields.items()},
            "parameters": {n: {"index": p.index, "access": p.access, "datatype": p.datatype,
                               "bit_length": p.bit_length, "default": p.default}
                           for n, p in dev.parameters.items()},
            "system_commands": list(dev.system_commands),
        }, True)
        for name in dev.parameters:
            self._publish_param(name)
        self.publish_status(force=True)

    # ------------------------------------------------------------------ #
    def handle_message(self, topic: str, payload: bytes | str) -> None:
        """Entry point for every MQTT message. Never raises: errors become events."""
        with self._lock:
            self._handle_message(topic, payload)

    def _handle_message(self, topic: str, payload: bytes | str) -> None:
        text = payload.decode("utf-8", "replace") if isinstance(payload, bytes) else payload
        try:
            data = json.loads(text) if text.strip() else {}
        except json.JSONDecodeError:
            self._event("bad_payload", f"Payload on {topic} is not JSON: {text[:80]!r}")
            return

        rel = topic[len(self.prefix) + 1:] if topic.startswith(self.prefix + "/") else topic
        parts = rel.split("/")
        try:
            if rel == "pd/out":
                self._on_command(data)
            elif len(parts) == 3 and parts[0] == "param" and parts[2] in ("set", "get"):
                self._on_param(parts[1], parts[2], data)
            elif rel == "system_command":
                self._on_system_command(data)
            elif rel == "sim/grasp_outcomes":
                outcomes = data if isinstance(data, list) else data.get("outcomes", [])
                self.gripper.queue_grasp_outcomes(bool(x) for x in outcomes)
                self.log.info("[SIM] queued grasp outcomes %s", outcomes)
            elif rel == "sim/drop_part":
                if self.gripper.drop_part():
                    self._event("part_lost", "[SIM] part slipped out of the fingers")
                self.publish_status()
        except Exception as exc:  # keep the bridge alive whatever a client sends
            self.log.exception("Error handling %s", topic)
            self._event("bridge_error", f"{type(exc).__name__}: {exc}")

    def _on_command(self, data: Any) -> None:
        if not isinstance(data, dict):
            self._event("bad_payload", "pd/out payload must be a JSON object")
            return
        seq = int(data.get("seq", self.cmd_seq + 1))
        layout = self.gripper.device.process_data_out
        if "raw" in data:
            raw = int(data["raw"])
        else:
            unknown = [k for k in data if k not in layout.fields and k != "seq"]
            if unknown:
                self._event("bad_payload", f"Unknown command signals {unknown}", seq)
                return
            raw = layout.encode({k: v for k, v in data.items() if k in layout.fields})
        try:
            result = self.gripper.apply_command(raw)
        except ValueError as exc:
            self._event("bad_payload", str(exc), seq)
            return
        self.cmd_seq = seq
        if not result.accepted:
            self.log.warning("Command rejected (seq %d): %s", seq, result.reason)
            self._event("command_rejected", result.reason, seq)
        else:
            self.log.info("Command seq %d: %s", seq, layout.decode(raw))
        self.publish_status(force=True)

    def _on_param(self, key: str, op: str, data: Any) -> None:
        request_id = data.get("request_id") if isinstance(data, dict) else None
        response: dict[str, Any] = {"request_id": request_id, "op": op}
        try:
            param = self.gripper.device.find_parameter(key)
            response.update(name=param.name, index=param.index, access=param.access)
            if op == "get":
                if not param.readable:
                    raise AccessDeniedError(f"Parameter '{param.name}' is write-only")
                response["value"] = self.gripper.read_param(param.name)
            else:
                value = data.get("value") if isinstance(data, dict) else data
                response["value"] = self.gripper.write_param(param.name, value)
                self.log.info("Parameter %s (index %d) set to %s", param.name, param.index, response["value"])
                self._publish_param(param.name)
            response["ok"] = True
        except (AccessDeniedError, KeyError, ValueError) as exc:
            response.update(ok=False, error=str(exc).strip("'\""))
            self.log.warning("Parameter %s %s rejected: %s", op, key, response["error"])
        self.publish(self.topic("param/response"), response, False)

    def _on_system_command(self, data: Any) -> None:
        value = data.get("value") if isinstance(data, dict) else data
        try:
            self.gripper.system_command(int(value))
        except (TypeError, ValueError) as exc:
            self._event("command_rejected", str(exc))
            return
        self._event("factory_reset", f"SystemCommand {value}: writable parameters restored to IODD defaults")
        for name in self.gripper.device.parameters:
            self._publish_param(name)

    # ------------------------------------------------------------------ #
    def tick(self) -> None:
        """Call periodically: advances the simulation and publishes changes."""
        with self._lock:
            self._tick()

    def _tick(self) -> None:
        self.gripper.update()
        state = self.gripper.state
        if state != self._last_state:
            if state == GripperState.CLOSED and self._last_state == GripperState.CLOSING:
                self._event("missed_grasp", "Gripper fully closed but PartGripped = 0 (no part detected)")
                self._publish_param("CycleCounter")
            elif state == GripperState.GRIPPING:
                self._event("part_gripped", "Part detected between the fingers")
                self._publish_param("CycleCounter")
            self._last_state = state
        self.publish_status()

    def status_payload(self) -> dict[str, Any]:
        g = self.gripper
        return {"raw": g.status_raw(), "bits": g.status_bits(), "state": g.state.value,
                "moving": g.moving, "position": round(g.position, 3), "cmd_seq": self.cmd_seq,
                "command": g.last_command,
                "GrippingForce": g.param_values.get("GrippingForce"),
                "CycleCounter": g.param_values.get("CycleCounter")}

    def publish_status(self, force: bool = False) -> None:
        status = self.status_payload()
        if force or status != self._last_status:
            self._last_status = status
            self.publish(self.topic("pd/in"), {**status, "stamp": time.time()}, True)

    def _publish_param(self, name: str) -> None:
        p = self.gripper.device.parameters[name]
        self.publish(self.topic(f"param/{name}"), {
            "name": name, "index": p.index, "access": p.access,
            "value": self.gripper.param_values[name], "label": p.label}, True)

    def _event(self, kind: str, message: str, seq: int | None = None) -> None:
        self.publish(self.topic("event"), {"type": kind, "message": message,
                                           "cmd_seq": seq, "stamp": time.time()}, False)
