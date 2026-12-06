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

from swerve_drive_amr_policy.model_package import validate_model_package
from swerve_drive_amr_policy.resources import get_default_model_package

model_package = get_default_model_package()

metadata = validate_model_package(model_package)

assert metadata["experiment_name"] == ("swerve-amr-navigation-v1")

print(f"bundled_model={model_package}")
print("Bundled model resource test passed.")
