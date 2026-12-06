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

import math

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan

from swerve_drive_amr_policy.adapters import (
    build_observation_from_messages,
    quaternion_to_yaw,
)


def quaternion(yaw):
    message = PoseStamped()
    message.pose.orientation.z = math.sin(yaw * 0.5)
    message.pose.orientation.w = math.cos(yaw * 0.5)
    return message.pose.orientation


def make_messages():
    odometry = Odometry()
    odometry.header.frame_id = "odom"
    odometry.child_frame_id = "base_footprint"
    odometry.pose.pose.orientation = quaternion(0.0)

    scan = LaserScan()
    scan.header.frame_id = "lidar_link"
    scan.angle_min = -math.pi
    scan.angle_increment = math.radians(1.0)
    scan.range_min = 0.10
    scan.range_max = 12.0
    scan.ranges = [12.0] * 360

    path = Path()
    path.header.frame_id = "odom"

    for x_value in (0.0, 2.0):
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.pose.position.x = x_value
        pose.pose.orientation = quaternion(0.0)
        path.poses.append(pose)

    goal = PoseStamped()
    goal.header.frame_id = "odom"
    goal.pose.position.x = 2.0
    goal.pose.orientation = quaternion(0.0)

    return odometry, scan, path, goal


assert np.isclose(quaternion_to_yaw(quaternion(math.pi * 0.5)), math.pi * 0.5)

odometry, scan, path, goal = make_messages()

observation = build_observation_from_messages(
    odometry=odometry,
    scan=scan,
    path=path,
    goal=goal,
    previous_action=np.zeros(3, dtype=np.float32),
    policy_frame="odom",
    base_frame="base_footprint",
    scan_frame="lidar_link",
)

assert observation.shape == (51,)
assert observation.dtype == np.float32
assert np.isfinite(observation).all()
assert np.all(observation >= -1.0)
assert np.all(observation <= 1.0)

invalid_cases = []

bad_odometry, scan, path, goal = make_messages()
bad_odometry.header.frame_id = "map"
invalid_cases.append((bad_odometry, scan, path, goal))

odometry, scan, bad_path, goal = make_messages()
bad_path.poses = bad_path.poses[:1]
invalid_cases.append((odometry, scan, bad_path, goal))

odometry, bad_scan, path, goal = make_messages()
bad_scan.header.frame_id = "base_link"
invalid_cases.append((odometry, bad_scan, path, goal))

odometry, scan, path, bad_goal = make_messages()
bad_goal.header.frame_id = "map"
invalid_cases.append((odometry, scan, path, bad_goal))

for messages in invalid_cases:
    try:
        build_observation_from_messages(
            odometry=messages[0],
            scan=messages[1],
            path=messages[2],
            goal=messages[3],
            previous_action=np.zeros(3),
            policy_frame="odom",
            base_frame="base_footprint",
            scan_frame="lidar_link",
        )
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid ROS input was accepted")

print("Policy inference adapter tests passed.")
