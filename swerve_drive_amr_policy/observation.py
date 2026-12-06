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

"""Policy observation construction."""

from dataclasses import dataclass

import numpy as np

from swerve_drive_amr_policy.reference_path import ReferencePath

OBSERVATION_SIZE = 51
BASE_OBSERVATION_SIZE = 15
OBSTACLE_SECTOR_COUNT = 36

PATH_PREVIEW_DISTANCE = 0.25
PATH_PREVIEW_NORMALIZATION = 3.0
GOAL_POSITION_NORMALIZATION = 5.0
PATH_ERROR_NORMALIZATION = 2.0
REMAINING_PATH_NORMALIZATION = 10.0

MAX_LINEAR_X_VELOCITY = 0.35
MAX_LINEAR_Y_VELOCITY = 0.35
MAX_ANGULAR_VELOCITY = 0.80
MAXIMUM_OBSTACLE_DISTANCE = 10.0


def _finite_scalar(name, value):
    result = float(value)

    if not np.isfinite(result):
        raise ValueError(f"{name} must be finite")

    return result


def _finite_vector(name, values, expected_shape):
    result = np.asarray(values, dtype=np.float64)

    if result.shape != expected_shape:
        raise ValueError(
            f"{name} must have shape " f"{expected_shape}; received " f"{result.shape}"
        )

    if not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain only " "finite values")

    return result


def _clip_normalized(value):
    return float(np.clip(value, -1.0, 1.0))


def _world_to_robot(world_x, world_y, robot_x, robot_y, robot_yaw):
    delta_x = world_x - robot_x
    delta_y = world_y - robot_y

    cosine = np.cos(robot_yaw)
    sine = np.sin(robot_yaw)

    return (
        float(cosine * delta_x + sine * delta_y),
        float(-sine * delta_x + cosine * delta_y),
    )


@dataclass(frozen=True)
class DeploymentObservation:
    """Inputs used to construct a policy observation."""

    robot_x: float
    robot_y: float
    robot_yaw: float
    body_velocity_x: float
    body_velocity_y: float
    angular_velocity: float
    reference_path: object
    goal_heading: float
    obstacle_distances: object
    previous_action: object


def build_policy_observation(state):
    """Return a 51-value policy observation."""
    if not isinstance(state, DeploymentObservation):
        raise TypeError("state must be a " "DeploymentObservation")

    robot_x = _finite_scalar("robot_x", state.robot_x)
    robot_y = _finite_scalar("robot_y", state.robot_y)
    robot_yaw = _finite_scalar("robot_yaw", state.robot_yaw)
    body_velocity_x = _finite_scalar("body_velocity_x", state.body_velocity_x)
    body_velocity_y = _finite_scalar("body_velocity_y", state.body_velocity_y)
    angular_velocity = _finite_scalar("angular_velocity", state.angular_velocity)
    goal_heading = _finite_scalar("goal_heading", state.goal_heading)

    path_points = np.asarray(state.reference_path, dtype=np.float64)

    if (
        path_points.ndim != 2
        or path_points.shape[1:] != (2,)
        or path_points.shape[0] < 2
    ):
        raise ValueError("reference_path must have shape " "(N, 2) with N >= 2")

    if not np.all(np.isfinite(path_points)):
        raise ValueError("reference_path must contain " "only finite values")

    obstacle_distances = _finite_vector(
        "obstacle_distances", state.obstacle_distances, (OBSTACLE_SECTOR_COUNT,)
    )

    if np.any(obstacle_distances < 0.0):
        raise ValueError("obstacle_distances must be " "non-negative")

    previous_action = _finite_vector("previous_action", state.previous_action, (3,))

    if np.any(np.abs(previous_action) > 1.0):
        raise ValueError("previous_action must be in " "the range [-1, 1]")

    reference_path = ReferencePath(path_points)

    path_state = reference_path.get_tracking_state(robot_x, robot_y, robot_yaw)

    preview_distance = min(
        reference_path.total_length,
        (path_state["distance_along_path"] + PATH_PREVIEW_DISTANCE),
    )

    preview_x, preview_y = reference_path.get_point_at_distance(preview_distance)

    local_preview_x, local_preview_y = _world_to_robot(
        preview_x, preview_y, robot_x, robot_y, robot_yaw
    )

    goal_x = float(reference_path.points[-1, 0])
    goal_y = float(reference_path.points[-1, 1])

    local_goal_x, local_goal_y = _world_to_robot(
        goal_x, goal_y, robot_x, robot_y, robot_yaw
    )

    goal_heading_error = ReferencePath.wrap_angle(goal_heading - robot_yaw)

    base_observation = np.array(
        [
            _clip_normalized(local_preview_x / PATH_PREVIEW_NORMALIZATION),
            _clip_normalized(local_preview_y / PATH_PREVIEW_NORMALIZATION),
            _clip_normalized(local_goal_x / GOAL_POSITION_NORMALIZATION),
            _clip_normalized(local_goal_y / GOAL_POSITION_NORMALIZATION),
            float(np.sin(path_state["heading_error"])),
            float(np.cos(path_state["heading_error"])),
            _clip_normalized(body_velocity_x / MAX_LINEAR_X_VELOCITY),
            _clip_normalized(body_velocity_y / MAX_LINEAR_Y_VELOCITY),
            _clip_normalized(angular_velocity / MAX_ANGULAR_VELOCITY),
            float(previous_action[0]),
            float(previous_action[1]),
            float(previous_action[2]),
            _clip_normalized(
                path_state["signed_path_error"] / PATH_ERROR_NORMALIZATION
            ),
            _clip_normalized(
                path_state["remaining_path_distance"] / REMAINING_PATH_NORMALIZATION
            ),
            _clip_normalized(goal_heading_error / np.pi),
        ],
        dtype=np.float32,
    )

    normalized_obstacles = np.clip(
        obstacle_distances / MAXIMUM_OBSTACLE_DISTANCE, 0.0, 1.0
    ).astype(np.float32, copy=False)

    observation = np.concatenate((base_observation, normalized_obstacles)).astype(
        np.float32, copy=False
    )

    if base_observation.shape != (BASE_OBSERVATION_SIZE,):
        raise RuntimeError("Base observation contract " "was violated")

    if observation.shape != (OBSERVATION_SIZE,):
        raise RuntimeError("Policy observation contract " "was violated")

    if not np.all(np.isfinite(observation)):
        raise RuntimeError("Policy observation contains " "nonfinite values")

    if np.any(observation < -1.0) or np.any(observation > 1.0):
        raise RuntimeError("Policy observation is outside " "the range [-1, 1]")

    return observation
