"""ROS 2 node: UR5e pick-and-place orchestrator  (pick_place_node).

What it does, in order:
  1. Listens to /vision/detections (camera frame).
  2. For each new object: checks validity and confidence, transforms the
     position to `base_link` with TF, checks reach (workspace + IK).
  3. Runs HOME -> PRE_GRASP -> GRASP -> CLOSE -> VERIFY_GRIP -> LIFT -> PLACE
     -> OPEN -> RETREAT through PickPlaceSequencer, using
        - Ur5eArm            : the simulated UR5e (ros2_control trajectory controller)
        - MqttGripperClient  : the gripper, over MQTT
  4. Publishes its state on /pick_place/state (ROS) and robot/pick_place/state (MQTT).
  5. When every detected object has been handled it prints a summary and,
     if exit_when_done is true, exits so the whole launch shuts down.

Threading: the ROS executor spins in the main thread (TF, joint states,
action results). The pick-and-place sequence is blocking, so it runs in a
worker thread. A shared stop_event lets Ctrl+C end everything quickly.
"""

from __future__ import annotations

import json
import queue
import sys
import threading
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .detection import CheckResult, Detection, FilterConfig, check_reach, parse_detections, precheck, transform_point
from .gripper_client import MqttGripperClient
from .manual_control import ControlError, ManualCommand, parse_command
from .mqtt_client import MqttClient
from .pick_place_logic import MoveResult, Phase, PickPlaceSequencer, SequenceConfig
from .ros_helpers import python_logger
from .settings import load_settings
from .sim_view import SceneTracker
from .ur5e_arm import Ur5eArm


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_place_node")
        self.declare_parameter("config_file", "")
        settings = load_settings(self.get_parameter("config_file").value or None)
        self.cfg = cfg = settings.get("pick_place", {})
        mqtt_cfg = settings.get("mqtt", {})
        self.log = python_logger(self, "pick_place")
        self.stop_event = threading.Event()
        self.finished = threading.Event()
        self.exit_code = 0
        self.base_frame = cfg.get("base_frame", "base_link")
        self.state_topic = mqtt_cfg.get("state_topic", "robot/pick_place/state")

        self.filter_cfg = FilterConfig(
            min_confidence=float(cfg.get("min_confidence", 0.7)),
            table_z_min=float(cfg.get("table_z_min", -0.05)),
            table_z_max=float(cfg.get("table_z_max", 0.40)),
            min_radius=float(cfg.get("min_radius", 0.20)),
            max_reach=float(cfg.get("max_reach", 0.80)),
            tcp_offset=float(cfg.get("tcp_offset", 0.15)),
            approach_height=float(cfg.get("approach_height", 0.10)))
        seq_cfg = SequenceConfig(
            place_position=tuple(float(v) for v in cfg.get("place_position", (0.15, 0.45, 0.05))),
            tcp_offset=self.filter_cfg.tcp_offset,
            approach_height=self.filter_cfg.approach_height,
            lift_height=float(cfg.get("lift_height", 0.20)),
            max_attempts=int(cfg.get("max_attempts", 2)),
            gripper_timeout_s=float(cfg.get("gripper_timeout_s", 5.0)))

        # Inputs: vision + TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._detections: dict[str, Detection] = {}
        self._order: list[str] = []
        self._det_lock = threading.Lock()
        self.create_subscription(String, "/vision/detections", self._on_detections, 10)
        self.state_pub = self.create_publisher(String, "/pick_place/state", 10)

        # Gripper over MQTT
        self.mqtt = MqttClient(mqtt_cfg.get("host", "localhost"), int(mqtt_cfg.get("port", 1883)),
                               client_id="pick_place_node", logger=self.log)
        self.gripper = MqttGripperClient(self.mqtt, mqtt_cfg.get("topic_prefix", "tg200"),
                                         self.log, stop_event=self.stop_event)
        self.mqtt.connect(timeout_s=30.0)

        # Simulated UR5e
        self.arm = Ur5eArm(self, cfg.get("trajectory_action", "/joint_trajectory_controller/follow_joint_trajectory"),
                           cfg.get("home_joints", [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]),
                           float(cfg.get("max_joint_speed", 1.0)), float(cfg.get("min_move_time_s", 1.0)),
                           self.stop_event, self.log)

        self.sequencer = PickPlaceSequencer(self.arm, self.gripper, seq_cfg, self.log,
                                            on_phase=self._publish_phase,
                                            should_stop=self.stop_event.is_set)
        self.outcomes: dict[str, str] = {}

        # 3D view for the web dashboard: real joint angles + box states on MQTT
        self.scene = SceneTracker(self.filter_cfg.tcp_offset)
        self.scene_topic = mqtt_cfg.get("scene_topic", "robot/sim/scene")
        self._active_object: str | None = None
        self.create_timer(1.0 / float(cfg.get("scene_rate_hz", 15.0)), self._publish_scene)

        # Manual control from the dashboard (robot/control/<kind>), executed by the worker thread
        self.home_joints = list(cfg.get("home_joints", [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]))
        self.grasp_script = list(settings.get("gripper", {}).get("simulation", {}).get("grasp_script", []))
        self.control_prefix = mqtt_cfg.get("control_prefix", "robot/control")
        self._ready = threading.Event()
        self._controls: queue.Queue[tuple[str, ManualCommand]] = queue.Queue(maxsize=1)
        self._manual_running = threading.Event()
        self.mqtt.subscribe(f"{self.control_prefix}/+", self._on_control)
        self.worker = threading.Thread(target=self._worker, name="pick_place_worker", daemon=True)
        self.worker.start()

    # ------------------------------------------------------------------ #
    # Vision input
    # ------------------------------------------------------------------ #
    def _on_detections(self, msg: String) -> None:
        try:
            detections = parse_detections(msg.data)
        except (json.JSONDecodeError, AttributeError) as exc:
            self.get_logger().warning(f"Ignoring malformed detection message: {exc}")
            return
        with self._det_lock:
            self._detections = {d.obj_id: d for d in detections}
            for d in detections:
                if d.obj_id not in self._order:
                    self._order.append(d.obj_id)

    def _snapshot(self) -> list[Detection]:
        with self._det_lock:
            return [self._detections[i] for i in self._order if i in self._detections]

    def _evaluate(self, det: Detection) -> CheckResult:
        """All checks for one detection; returns the base_link position if OK."""
        pre = precheck(det, self.filter_cfg)
        if not pre.ok:
            return pre
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, det.frame_id, Time(),
                                                 timeout=Duration(seconds=1.0))
        except TransformException as exc:
            return CheckResult(False, f"no TF {det.frame_id} -> {self.base_frame}: {exc}")
        tr, rot = tf.transform.translation, tf.transform.rotation
        position = transform_point(det.position, (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))
        return check_reach(position, self.filter_cfg, det.yaw)

    def _current_target(self, obj_id: str):
        """Latest valid base_link position of an object (re-read on every retry)."""
        with self._det_lock:
            det = self._detections.get(obj_id)
        if det is None:
            return None
        result = self._evaluate(det)
        return result.position_base if result.ok else None

    # ------------------------------------------------------------------ #
    # Worker thread
    # ------------------------------------------------------------------ #
    def _worker(self) -> None:
        try:
            if not self._wait_ready():
                self.exit_code = 1
                return
            self._demo_parameters()
            self._ready.set()
            idle_since = None
            while not self.stop_event.is_set():
                detections = self._snapshot()
                pending = [d for d in detections if d.obj_id not in self.outcomes]
                if not pending:
                    if self._run_control():
                        idle_since = None
                        continue
                    if detections and self.cfg.get("exit_when_done", True):
                        idle_since = idle_since or time.monotonic()
                        if time.monotonic() - idle_since > float(self.cfg.get("idle_exit_s", 4.0)):
                            self._summary()
                            return
                    time.sleep(0.2)
                    continue
                idle_since = None
                self._handle(pending[0])
        except Exception as exc:
            self.log.exception(f"Pick-and-place worker crashed: {exc}")
            self.exit_code = 1
        finally:
            self.finished.set()

    def _wait_ready(self) -> bool:
        timeout = float(self.cfg.get("startup_timeout_s", 90.0))
        self.log.info("Waiting for UR5e controller, joint states, gripper status and TF ...")
        if not self.arm.wait_ready(timeout):
            self.log.error("UR5e trajectory controller / joint states not available")
            return False
        if not self.gripper.wait_ready(timeout):
            self.log.error("No gripper status on MQTT - is gripper_iodd_node running?")
            return False
        deadline = time.monotonic() + timeout
        while not self.stop_event.is_set():
            detections = self._snapshot()
            if detections and self.tf_buffer.can_transform(
                    self.base_frame, detections[0].frame_id, Time(), timeout=Duration(seconds=0.5)):
                break
            if time.monotonic() > deadline:
                self.log.error("No detections or no TF camera -> base_link - is vision_publisher_node running?")
                return False
            time.sleep(0.2)
        self.log.info("All systems ready - starting pick-and-place")
        return True

    def _demo_parameters(self) -> None:
        """Write GrippingForce (rw) and show that CycleCounter (ro) is protected."""
        force = self.cfg.get("gripping_force")
        if force is not None:
            r = self.gripper.set_parameter("GrippingForce", int(force))
            self.log.info(f"Set GrippingForce (index {r.get('index')}) -> "
                          f"{'OK value=' + str(r.get('value')) if r.get('ok') else 'FAILED: ' + str(r.get('error'))}")
        if self.cfg.get("demo_write_read_only", True):
            r = self.gripper.set_parameter("CycleCounter", 0)
            if r.get("ok"):
                self.log.error("CycleCounter write was ACCEPTED - access rights not enforced!")
            else:
                self.log.info(f"Write to CycleCounter correctly rejected: {r.get('error')}")

    def _handle(self, det: Detection) -> None:
        check = self._evaluate(det)
        if not check.ok:
            self.outcomes[det.obj_id] = f"REJECTED - {check.reason}"
            self.log.warning(f"Detection '{det.obj_id}' rejected: {check.reason}")
            self._publish_phase(Phase.IDLE, {"object": det.obj_id, "rejected": check.reason})
            return
        x, y, z = check.position_base
        self.log.info(f"Detection '{det.obj_id}' accepted (confidence {det.confidence:.2f}) at "
                      f"base_link ({x:.3f}, {y:.3f}, {z:.3f})")
        result = self.sequencer.run(det.obj_id, lambda: self._current_target(det.obj_id), det.yaw)
        self.outcomes[det.obj_id] = (f"PLACED (attempts: {result.attempts})" if result.success
                                     else f"ABORTED - {result.reason}")
        # publish again so the dashboard's outcome list also shows this object's final result
        self._publish_phase(self.sequencer.phase, {"object": det.obj_id, "attempt": result.attempts})

    def _summary(self) -> None:
        status = self.gripper.status or {}
        lines = ["", "=" * 64, " PICK-AND-PLACE DEMO SUMMARY", "=" * 64]
        lines += [f" {obj:<14} {outcome}" for obj, outcome in self.outcomes.items()]
        lines += [f" Gripper CycleCounter: {status.get('CycleCounter')}   "
                  f"GrippingForce: {status.get('GrippingForce')}", "=" * 64]
        self.log.info("\n".join(lines))
        self._publish_phase(Phase.DONE, {"summary": self.outcomes})

    def _publish_phase(self, phase: Phase, info: dict) -> None:
        busy = phase not in (Phase.IDLE, Phase.ABORTED, Phase.DONE)
        self._active_object = info.get("object") if busy else None
        payload = {"phase": phase.value, **info, "outcomes": dict(self.outcomes), "stamp": time.time()}
        text = json.dumps(payload, default=str)
        try:
            self.state_pub.publish(String(data=text))
            self.mqtt.publish(self.state_topic, text, retain=True)
        except Exception:
            pass  # shutting down

    # ------------------------------------------------------------------ #
    # Manual control (dashboard)
    # ------------------------------------------------------------------ #
    def _demo_busy(self) -> bool:
        return any(d.obj_id not in self.outcomes for d in self._snapshot())

    def _reply(self, kind: str, ok: bool, detail: str) -> None:
        try:
            self.mqtt.publish(f"{self.control_prefix}/response",
                              json.dumps({"command": kind, "ok": ok, "detail": detail, "stamp": time.time()}))
        except Exception:
            pass  # shutting down

    def _on_control(self, topic: str, payload: bytes) -> None:
        """MQTT thread: check the command and hand it to the worker (never moves the arm here)."""
        kind = topic.rsplit("/", 1)[-1]
        if kind == "response":
            return
        try:
            if not self._ready.is_set():
                raise ControlError("robot is still starting up")
            if self.finished.is_set():
                raise ControlError("the demo has finished and the node is exiting (start with EXIT_WHEN_DONE=false)")
            if self._demo_busy():
                raise ControlError("the pick-and-place demo is running - wait until it has finished")
            if self._manual_running.is_set():
                raise ControlError("the arm is still executing the previous command")
            command = parse_command(kind, payload, self.home_joints, self.filter_cfg.tcp_offset)
            self._controls.put_nowait((kind, command))
        except ControlError as exc:
            self.log.warning(f"Manual command '{kind}' refused: {exc}")
            self._reply(kind, False, str(exc))
        except queue.Full:
            self._reply(kind, False, "robot is busy with the previous command")

    def _run_control(self) -> bool:
        """Worker thread: execute one queued manual command. Returns False if there was none."""
        try:
            kind, command = self._controls.get_nowait()
        except queue.Empty:
            return False
        self._manual_running.set()
        try:
            self._execute_control(kind, command)
        finally:
            self._manual_running.clear()
        return True

    def _execute_control(self, kind: str, command: ManualCommand) -> None:
        if command.kind == "restart_demo":
            self.log.info("Manual: restarting the demo")
            self.gripper.open()
            self.arm.move_home()
            self.mqtt.publish(f"{self.gripper.prefix}/sim/grasp_outcomes", json.dumps(self.grasp_script))
            self.scene.reset()
            self.outcomes.clear()
            self._publish_phase(Phase.IDLE, {"object": None})
            self._reply(kind, True, "demo restarted")
            return
        self.log.info(f"Manual: move joints to {[round(v, 3) for v in command.positions]}")
        result = self.arm.move_joints(command.positions)
        self._reply(kind, result == MoveResult.OK, f"motion {result.value.lower()}")

    # ------------------------------------------------------------------ #
    # 3D view
    # ------------------------------------------------------------------ #
    def _camera_to_base(self, det: Detection):
        """Camera position of a box in base_link, or None (no position / no TF yet)."""
        if det.position is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, det.frame_id, Time())
        except TransformException:
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return transform_point(det.position, (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

    def _publish_scene(self) -> None:
        q = self.arm.current_joints()
        if q is None or self.stop_event.is_set():
            return
        seen = [(d.obj_id, self._camera_to_base(d)) for d in self._snapshot()]
        scene = self.scene.update(q, seen, dict(self.outcomes), self._active_object,
                                  self.gripper.part_gripped())
        scene["busy"] = not self._ready.is_set() or self._demo_busy()
        scene["moving"] = self._manual_running.is_set() or not self._controls.empty()
        try:
            self.mqtt.publish(self.scene_topic, json.dumps(scene))
        except Exception:
            pass  # shutting down

    # ------------------------------------------------------------------ #
    def shutdown(self) -> None:
        self.stop_event.set()
        self.worker.join(timeout=8.0)
        try:
            self.mqtt.close()
        except Exception:
            pass


def main():
    rclpy.init(args=sys.argv)
    node = None
    code = 0
    try:
        node = PickPlaceNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        while rclpy.ok() and not node.finished.is_set():
            executor.spin_once(timeout_sec=0.1)
        code = node.exit_code
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        (node.get_logger() if node else rclpy.logging.get_logger("pick_place_node")).fatal(
            f"{type(exc).__name__}: {exc}")
        code = 1
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
