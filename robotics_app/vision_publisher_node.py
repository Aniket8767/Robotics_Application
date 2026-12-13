"""ROS 2 node: SIMULATED vision publisher  (vision_publisher_node).

Pretends to be an overhead camera. It publishes:
  * /vision/detections      std_msgs/String (JSON): every detected object with
                            id, position in the CAMERA frame, confidence, valid flag
  * /vision/candidate_poses geometry_msgs/PoseArray (camera frame), handy in RViz
  * a static TF  world -> camera_link  so other nodes can transform the
    detections into the robot base frame.

It publishes good AND bad detections on purpose (see config/settings.yaml);
deciding what to pick is the job of the pick-and-place node.
"""

from __future__ import annotations

import json
import random
import time

from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from .ros_helpers import run_node
from .settings import load_settings
from .vision_scene import build_frame, camera_to_parent_quaternion


class VisionPublisherNode(Node):
    def __init__(self):
        super().__init__("vision_publisher_node")
        self.declare_parameter("config_file", "")
        settings = load_settings(self.get_parameter("config_file").value or None)
        self.cfg = settings.get("vision", {})
        self.frame = self.cfg.get("camera_frame", "camera_link")
        self.objects = self.cfg.get("objects", [])
        self.noise = float(self.cfg.get("noise_std_m", 0.0))
        self.rng = random.Random(self.cfg.get("random_seed", 0))

        self._publish_camera_tf()
        self.pub = self.create_publisher(String, "/vision/detections", 10)
        self.pose_pub = self.create_publisher(PoseArray, "/vision/candidate_poses", 10)
        self.create_timer(1.0 / float(self.cfg.get("publish_rate_hz", 2.0)), self._publish)
        self.get_logger().warning("Camera is SIMULATED - detections come from config/settings.yaml")
        self.get_logger().info(f"Publishing {len(self.objects)} simulated objects in frame '{self.frame}'")

    def _publish_camera_tf(self) -> None:
        pose = self.cfg.get("camera_pose", {})
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.cfg.get("parent_frame", "world")
        t.child_frame_id = self.frame
        t.transform.translation.x = float(pose.get("x", 0.0))
        t.transform.translation.y = float(pose.get("y", 0.0))
        t.transform.translation.z = float(pose.get("z", 0.0))
        q = camera_to_parent_quaternion(float(pose.get("roll", 0.0)), float(pose.get("pitch", 0.0)),
                                        float(pose.get("yaw", 0.0)))
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self._tf = StaticTransformBroadcaster(self)
        self._tf.sendTransform(t)

    def _publish(self) -> None:
        frame = build_frame(self.objects, self.frame, time.time(), self.noise, self.rng)
        self.pub.publish(String(data=json.dumps(frame)))

        poses = PoseArray()
        poses.header.stamp = self.get_clock().now().to_msg()
        poses.header.frame_id = self.frame
        for det in frame["detections"]:
            if det["position"]:
                p = Pose()
                p.position.x, p.position.y, p.position.z = (det["position"][k] for k in "xyz")
                p.orientation.w = 1.0
                poses.poses.append(p)
        self.pose_pub.publish(poses)


def main():
    run_node(VisionPublisherNode)


if __name__ == "__main__":
    main()
