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

from pathlib import Path
import pickle

import numpy as np
from stable_baselines3 import PPO

from swerve_drive_amr_policy.normalization import load_observation_normalizer
from swerve_drive_amr_policy.observation import (
    DeploymentObservation,
    build_policy_observation,
)
from swerve_drive_amr_policy.policy_runner import OfflinePolicyRunner
from swerve_drive_amr_policy.reference_path import ReferencePath

package = Path(
    "/home/kim/swerve_drive_amr_ws/src/"
    "swerve_drive_amr_policy/models/"
    "swerve-amr-navigation-v1"
)

path = ReferencePath([[0.0, 0.0], [2.0, 0.0]])

state = path.get_tracking_state(0.0, 0.0, 0.0)

assert np.isclose(state["signed_path_error"], 0.0)
assert np.isclose(state["heading_error"], 0.0)

observation = build_policy_observation(
    DeploymentObservation(
        robot_x=0.0,
        robot_y=0.0,
        robot_yaw=0.0,
        body_velocity_x=0.0,
        body_velocity_y=0.0,
        angular_velocity=0.0,
        reference_path=path.points,
        goal_heading=0.0,
        obstacle_distances=np.full(36, 10.0, dtype=np.float32),
        previous_action=np.zeros(3, dtype=np.float32),
    )
)

assert observation.shape == (51,)
assert observation.dtype == np.float32
assert np.isfinite(observation).all()

normalizer = load_observation_normalizer(package / "normalization.pkl")

with (package / "normalization.pkl").open("rb") as stream:
    saved = pickle.load(stream)

saved.training = False
saved.norm_reward = False

expected_normalized = saved.normalize_obs(observation.reshape(1, 51))

actual_normalized = normalizer.normalize(observation).reshape(1, 51)

np.testing.assert_array_equal(actual_normalized, expected_normalized)

model = PPO.load(str(package / "model.zip"), device="cpu")

expected_action, _ = model.predict(expected_normalized, deterministic=True)

expected_action = np.clip(
    np.asarray(expected_action, dtype=np.float32).reshape(3), -1.0, 1.0
)

with OfflinePolicyRunner(package, device="cpu") as runner:
    first = runner.predict(observation)
    second = runner.predict(observation)

np.testing.assert_array_equal(first.normalized_action, expected_action)

np.testing.assert_array_equal(first.normalized_action, second.normalized_action)

assert abs(first.linear_x) <= (0.35 + 1e-12)
assert abs(first.linear_y) <= (0.35 + 1e-12)
assert abs(first.angular_z) <= (0.80 + 1e-12)

assert runner.closed is True

print("Standalone observation, normalization, " "and inference runtime passed.")
print("normalized_action=" f"{first.normalized_action.tolist()}")
print("velocity_command=" f"{[first.linear_x, first.linear_y, first.angular_z]}")
