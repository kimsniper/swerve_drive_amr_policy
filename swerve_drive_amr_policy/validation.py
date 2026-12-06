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

"""Policy data validation utilities."""

import numpy as np


def validate_observation(observation):
    """Return an observation as a float32 vector."""
    result = np.asarray(observation, dtype=np.float32)

    if result.ndim != 1:
        raise ValueError("Observation must be one-dimensional")

    if not np.all(np.isfinite(result)):
        raise ValueError("Observation must contain only " "finite values")

    return result


def validate_action(action):
    """Return a clipped three-value action."""
    result = np.asarray(action, dtype=np.float32).reshape(-1)

    if result.shape != (3,):
        raise ValueError("Action must have shape (3,)")

    if not np.all(np.isfinite(result)):
        raise ValueError("Action must contain only finite values")

    return np.clip(result, -1.0, 1.0).astype(np.float32, copy=False)
