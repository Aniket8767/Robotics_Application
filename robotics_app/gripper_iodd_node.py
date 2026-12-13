"""ROS 2 node: IODD gripper bridge  (gripper_iodd_node).

1. At startup, parses TwoGrip-TG200-IODD1.1.xml (iodd_parser.py).
2. Creates the SIMULATED gripper whose bit layout comes from that file.
3. Connects to the Mosquitto broker and exposes process data and parameters
   over MQTT (gripper_bridge.py documents every topic).
4. A ROS timer advances finger travel and publishes status changes.

Real-hardware note: to drive a physical TG-200 through an IO-Link master,
only SimulatedGripper would be replaced by a class that reads/writes the
master's process data. The MQTT interface would stay the same.
"""

from __future__ import annotations

from rclpy.node import Node

from .gripper_bridge import GripperBridge
from .gripper_model import SimulatedGripper
from .iodd_parser import load_iodd
from .mqtt_client import MqttClient
from .ros_helpers import python_logger, run_node
from .settings import iodd_path, load_settings


class GripperIODDNode(Node):
    def __init__(self):
        super().__init__("gripper_iodd_node")
        self.declare_parameter("config_file", "")
        settings = load_settings(self.get_parameter("config_file").value or None)
        log = python_logger(self, "gripper")
        cfg = settings.get("gripper", {})
        mqtt_cfg = settings.get("mqtt", {})
        prefix = mqtt_cfg.get("topic_prefix", "tg200")

        # 1. Parse the IODD file (fails loudly if missing or malformed).
        path = iodd_path(settings)
        device = load_iodd(path)
        self.get_logger().info(f"Loaded IODD {path.name}: {device.product_name} "
                               f"(vendor {device.vendor_id}, device {device.device_id})")
        for title, layout in (("ProcessDataOut", device.process_data_out),
                              ("ProcessDataIn", device.process_data_in)):
            bits = ", ".join(f"{n}=bit{f.bit_offset}" for n, f in layout.fields.items())
            self.get_logger().info(f"  {title} ({layout.bit_length} bit): {bits}")
        for p in device.parameters.values():
            self.get_logger().info(f"  Parameter {p.name}: index {p.index}, {p.access}, "
                                   f"{p.datatype}/{p.bit_length} bit, default {p.default}")

        # 2. Simulated device.
        sim = cfg.get("simulation", {})
        self.gripper = SimulatedGripper(
            device,
            open_time_s=float(cfg.get("open_time_s", 0.8)),
            close_time_s=float(cfg.get("close_time_s", 1.2)),
            part_width_position=float(cfg.get("part_width_position", 0.35)),
            default_part_present=bool(sim.get("default_part_present", True)),
            grasp_script=[bool(x) for x in sim.get("grasp_script", [])],
        )
        self.get_logger().warning("Gripper is SIMULATED - no IO-Link hardware is connected")

        # 3. MQTT bridge.
        self._online_topic = f"{prefix}/bridge/online"
        self.mqtt = MqttClient(mqtt_cfg.get("host", "localhost"), int(mqtt_cfg.get("port", 1883)),
                               client_id="tg200_gripper_node", logger=log,
                               will=(self._online_topic, "false"))
        self.bridge = GripperBridge(self.gripper, self.mqtt.publish, prefix, logger=log)
        for topic in self.bridge.subscriptions():
            self.mqtt.subscribe(topic, self.bridge.handle_message)
        self.mqtt.connect(timeout_s=30.0)
        self.mqtt.publish(self._online_topic, "true", retain=True)
        self.bridge.start()

        # 4. Timers: simulate travel + publish changes, plus a heartbeat.
        self.create_timer(1.0 / float(cfg.get("update_rate_hz", 50)), self.bridge.tick)
        self.create_timer(float(cfg.get("heartbeat_s", 1.0)),
                          lambda: self.bridge.publish_status(force=True))
        self.get_logger().info(f"Gripper bridge ready on MQTT prefix '{prefix}/'")

    def destroy_node(self):
        try:
            self.mqtt.publish(self._online_topic, "false", retain=True)
            self.mqtt.close()
        except Exception:
            pass
        return super().destroy_node()


def main():
    run_node(GripperIODDNode)


if __name__ == "__main__":
    main()
