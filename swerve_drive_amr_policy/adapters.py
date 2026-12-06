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

"""ROS message conversion utilities."""

import math

import numpy as np

from swerve_drive_amr_policy.lidar import sectorize_lidar_scan
from swerve_drive_amr_policy.observation import (
    DeploymentObservation,
    build_policy_observation,
)


def quaternion_to_yaw(quaternion):
    """Return the planar yaw of a quaternion."""
    values = np.asarray(
        [quaternion.x, quaternion.y, quaternion.z, quaternion.w], dtype=np.float64
    )

    if not np.all(np.isfinite(values)):
        raise ValueError("Quaternion must contain only " "finite values")

    norm = float(np.linalg.norm(values))

    if norm <= 1e-12:
        raise ValueError("Quaternion norm must be positive")

    x, y, z, w = values / norm

    sine = 2.0 * (w * z + x * y)
    cosine = 1.0 - 2.0 * (y * y + z * z)

    return float(math.atan2(sine, cosine))


def path_points_from_message(message, expected_frame):
    """Return path coordinates as an N-by-2 array."""
    if message.header.frame_id != expected_frame:
        raise ValueError("Path frame does not match the " "configured policy frame")

    if len(message.poses) < 2:
        raise ValueError("Reference path requires at least " "two poses")

    points = np.asarray(
        [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses],
        dtype=np.float64,
    )

    if points.ndim != 2 or points.shape[1] != 2 or not np.all(np.isfinite(points)):
        raise ValueError("Reference path must contain finite " "two-dimensional points")

    for pose in message.poses:
        pose_frame = pose.header.frame_id

        if pose_frame and pose_frame != expected_frame:
            raise ValueError(
                "Path pose frame does not match " "the configured policy frame"
            )

    return points


def build_observation_from_messages(
    odometry, scan, path, goal, previous_action, policy_frame, base_frame, scan_frame
):
    """Build a policy observation from ROS messages."""
    if odometry.header.frame_id != policy_frame:
        raise ValueError(
            "Odometry pose frame does not match " "the configured policy frame"
        )

    if odometry.child_frame_id != base_frame:
        raise ValueError(
            "Odometry twist frame does not match " "the configured base frame"
        )

    if scan.header.frame_id != scan_frame:
        raise ValueError("LaserScan frame does not match the " "configured scan frame")

    if goal.header.frame_id != policy_frame:
        raise ValueError("Goal frame does not match the " "configured policy frame")

    reference_path = path_points_from_message(path, policy_frame)

    robot_yaw = quaternion_to_yaw(odometry.pose.pose.orientation)
    goal_heading = quaternion_to_yaw(goal.pose.orientation)

    sectors = sectorize_lidar_scan(
        scan.ranges,
        angle_min=scan.angle_min,
        angle_increment=(scan.angle_increment),
        range_min=scan.range_min,
        range_max=scan.range_max,
    )

    return build_policy_observation(
        DeploymentObservation(
            robot_x=(odometry.pose.pose.position.x),
            robot_y=(odometry.pose.pose.position.y),
            robot_yaw=robot_yaw,
            body_velocity_x=(odometry.twist.twist.linear.x),
            body_velocity_y=(odometry.twist.twist.linear.y),
            angular_velocity=(odometry.twist.twist.angular.z),
            reference_path=reference_path,
            goal_heading=goal_heading,
            obstacle_distances=sectors,
            previous_action=previous_action,
        )
    )
