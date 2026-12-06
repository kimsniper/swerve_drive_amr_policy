# Copyright 2026 Mezael Docoy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS 2 policy inference node."""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from swerve_drive_amr_policy.adapters import build_observation_from_messages
from swerve_drive_amr_policy.policy_runner import OfflinePolicyRunner
from swerve_drive_amr_policy.resources import get_default_model_package


class PolicyInferenceNode(Node):
    """Run policy inference from ROS 2 inputs."""

    def __init__(self):
        super().__init__("policy_inference")

        self.declare_parameter("model_package", "")
        self.declare_parameter("device", "cpu")
        self.declare_parameter("odometry_topic", "/odometry/filtered")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("reference_path_topic", "/policy/reference_path")
        self.declare_parameter("goal_topic", "/policy/goal_pose")
        self.declare_parameter("policy_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("scan_frame", "lidar_link")
        self.declare_parameter("inference_rate", 10.0)
        self.declare_parameter("input_timeout", 0.5)

        model_package = (
            self.get_parameter("model_package").get_parameter_value().string_value
        )

        if not model_package:
            model_package = str(get_default_model_package())

        device = self.get_parameter("device").get_parameter_value().string_value
        inference_rate = (
            self.get_parameter("inference_rate").get_parameter_value().double_value
        )
        self.input_timeout = (
            self.get_parameter("input_timeout").get_parameter_value().double_value
        )

        if inference_rate <= 0.0:
            raise ValueError("inference_rate must be positive")

        if self.input_timeout <= 0.0:
            raise ValueError("input_timeout must be positive")

        self.policy_frame = self._string_parameter("policy_frame")
        self.base_frame = self._string_parameter("base_frame")
        self.scan_frame = self._string_parameter("scan_frame")

        self.runner = OfflinePolicyRunner(model_package, device=device)

        self.odometry = None
        self.scan = None
        self.path = None
        self.goal = None

        self.received_times = {}
        self.previous_action = np.zeros(3, dtype=np.float32)
        self.waiting_reason = None

        self.odometry_subscription = self.create_subscription(
            Odometry,
            self._string_parameter("odometry_topic"),
            self._odometry_callback,
            10,
        )
        self.scan_subscription = self.create_subscription(
            LaserScan, self._string_parameter("scan_topic"), self._scan_callback, 10
        )
        self.path_subscription = self.create_subscription(
            Path,
            self._string_parameter("reference_path_topic"),
            self._path_callback,
            10,
        )
        self.goal_subscription = self.create_subscription(
            PoseStamped, self._string_parameter("goal_topic"), self._goal_callback, 10
        )

        self.timer = self.create_timer(1.0 / inference_rate, self._inference_callback)

        self.get_logger().info(
            "Read-only policy inference started; " "velocity publication is absent."
        )

    def _string_parameter(self, name):
        value = self.get_parameter(name).get_parameter_value().string_value

        if not value:
            raise ValueError(f"{name} must not be empty")

        return value

    def _record(self, name, message):
        setattr(self, name, message)
        self.received_times[name] = self.get_clock().now()

    def _odometry_callback(self, message):
        self._record("odometry", message)

    def _scan_callback(self, message):
        self._record("scan", message)

    def _path_callback(self, message):
        self._record("path", message)

    def _goal_callback(self, message):
        self._record("goal", message)

    def _inputs_ready(self):
        names = ("odometry", "scan", "path", "goal")

        missing = [name for name in names if getattr(self, name) is None]

        if missing:
            return (False, "missing inputs: " + ", ".join(missing))

        now = self.get_clock().now()

        stale = [
            name
            for name in names
            if (now - self.received_times[name]).nanoseconds > self.input_timeout * 1e9
        ]

        if stale:
            return (False, "stale inputs: " + ", ".join(stale))

        return True, ""

    def _log_waiting(self, reason):
        if reason == self.waiting_reason:
            return

        self.waiting_reason = reason
        self.get_logger().warning("Inference paused: " + reason)

    def _inference_callback(self):
        ready, reason = self._inputs_ready()

        if not ready:
            self._log_waiting(reason)
            return

        try:
            observation = build_observation_from_messages(
                odometry=self.odometry,
                scan=self.scan,
                path=self.path,
                goal=self.goal,
                previous_action=(self.previous_action),
                policy_frame=(self.policy_frame),
                base_frame=self.base_frame,
                scan_frame=self.scan_frame,
            )
            command = self.runner.predict(observation)
        except (RuntimeError, TypeError, ValueError) as exception:
            self._log_waiting("invalid input: " + str(exception))
            return

        self.waiting_reason = None
        self.previous_action = command.normalized_action.copy()

        self.get_logger().info(
            "prediction "
            f"vx={command.linear_x:.6f} "
            f"vy={command.linear_y:.6f} "
            f"wz={command.angular_z:.6f}; "
            "not published"
        )

    def destroy_node(self):
        self.runner.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = PolicyInferenceNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
