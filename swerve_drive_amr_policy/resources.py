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

"""Package resource lookup utilities."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

PACKAGE_NAME = "swerve_drive_amr_policy"
DEFAULT_MODEL_NAME = "swerve-amr-navigation-v1"


def get_default_model_package():
    """Return the default model package path."""
    share_directory = Path(get_package_share_directory(PACKAGE_NAME))

    model_directory = share_directory / "models" / DEFAULT_MODEL_NAME

    if not model_directory.is_dir():
        raise FileNotFoundError(
            "Bundled model package is missing: " f"{model_directory}"
        )

    return model_directory
