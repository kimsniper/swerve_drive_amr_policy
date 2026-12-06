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

"""PPO policy execution utilities."""

from dataclasses import dataclass

import numpy as np
from stable_baselines3 import PPO

from swerve_drive_amr_policy.normalization import (
    OBSERVATION_SIZE,
    load_observation_normalizer,
)
from swerve_drive_amr_policy.package_policy import resolve_package_policy
from swerve_drive_amr_policy.validation import validate_action, validate_observation

LINEAR_X_LIMIT = 0.35
LINEAR_Y_LIMIT = 0.35
ANGULAR_Z_LIMIT = 0.80


@dataclass(frozen=True)
class VelocityCommand:
    """Body-velocity command values."""

    linear_x: float
    linear_y: float
    angular_z: float
    normalized_action: np.ndarray

    def __post_init__(self):
        command = np.asarray(
            [self.linear_x, self.linear_y, self.angular_z], dtype=np.float64
        )

        if not np.all(np.isfinite(command)):
            raise ValueError("Velocity command must be finite")

        action = np.asarray(self.normalized_action, dtype=np.float32)

        if action.shape != (3,):
            raise ValueError("normalized_action must have " "shape (3,)")

        if not np.all(np.isfinite(action)):
            raise ValueError("normalized_action must be finite")

        if np.any(np.abs(action) > 1.0):
            raise ValueError("normalized_action must be in " "[-1, 1]")


class OfflinePolicyRunner:
    """Load and execute a PPO policy."""

    def __init__(self, package_directory, device="cpu"):
        self.files = resolve_package_policy(package_directory)
        self.closed = False

        self.normalizer = load_observation_normalizer(self.files.normalization_path)

        self.model = PPO.load(str(self.files.model_path), device=device)

        if self.model.observation_space.shape != (OBSERVATION_SIZE,):
            raise ValueError("Policy observation shape must " "be (51,)")

        if self.model.action_space.shape != (3,):
            raise ValueError("Policy action shape must be (3,)")

    @property
    def experiment_name(self):
        return self.files.experiment_name

    def predict(self, observation):
        """Return a deterministic velocity command."""
        if self.closed:
            raise RuntimeError("Offline policy runner is closed")

        raw = validate_observation(observation)

        if raw.shape != (OBSERVATION_SIZE,):
            raise ValueError("Policy observation must have " "shape (51,)")

        normalized = self.normalizer.normalize(raw).reshape(1, OBSERVATION_SIZE)

        action, _ = self.model.predict(normalized, deterministic=True)

        normalized_action = validate_action(action)

        command = normalized_action.astype(np.float64) * np.array(
            [LINEAR_X_LIMIT, LINEAR_Y_LIMIT, ANGULAR_Z_LIMIT], dtype=np.float64
        )

        return VelocityCommand(
            linear_x=float(command[0]),
            linear_y=float(command[1]),
            angular_z=float(command[2]),
            normalized_action=(normalized_action.copy()),
        )

    def close(self):
        """Close the policy runner."""
        self.closed = True

    def __enter__(self):
        if self.closed:
            raise RuntimeError("Offline policy runner is closed")

        return self

    def __exit__(self, exception_type, exception, traceback):
        del exception_type
        del exception
        del traceback

        self.close()
        return False
