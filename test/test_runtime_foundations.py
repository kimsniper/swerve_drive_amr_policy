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

import numpy as np

from swerve_drive_amr_policy.lidar import sectorize_lidar_scan
from swerve_drive_amr_policy.package_policy import resolve_package_policy
from swerve_drive_amr_policy.validation import validate_action, validate_observation

package = Path(
    "/home/kim/swerve_drive_amr_ws/src/"
    "swerve_drive_amr_policy/models/"
    "swerve-amr-navigation-v1"
)

files = resolve_package_policy(package)

assert files.experiment_name == ("swerve-amr-navigation-v1")
assert files.model_path.is_file()
assert files.normalization_path.is_file()

observation = validate_observation(np.zeros(51))

assert observation.shape == (51,)
assert observation.dtype == np.float32

action = validate_action([[2.0, -0.5, -2.0]])

np.testing.assert_array_equal(action, np.array([1.0, -0.5, -1.0], dtype=np.float32))

scan = np.full(360, 12.0, dtype=np.float32)
scan[180:190] = 0.75

sectors = sectorize_lidar_scan(
    scan,
    angle_min=-np.pi,
    angle_increment=np.deg2rad(1.0),
    range_min=0.10,
    range_max=12.0,
)

assert sectors.shape == (36,)
assert sectors.dtype == np.float32
assert np.isclose(sectors[18], 0.75)

print("Standalone runtime foundation tests passed.")
