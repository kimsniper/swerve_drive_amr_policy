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

"""Model package path resolution."""

from dataclasses import dataclass
from pathlib import Path

from swerve_drive_amr_policy.model_package import validate_model_package


@dataclass(frozen=True)
class PackagePolicyFiles:
    """Paths to model package files."""

    package_directory: Path
    model_path: Path
    normalization_path: Path
    package_manifest_path: Path
    experiment_name: str


def resolve_package_policy(path):
    """Resolve files in a model package."""
    package_directory = Path(path).resolve()
    metadata = validate_model_package(package_directory)
    experiment_name = metadata["experiment_name"]

    return PackagePolicyFiles(
        package_directory=package_directory,
        model_path=(package_directory / "model.zip"),
        normalization_path=(package_directory / "normalization.pkl"),
        package_manifest_path=(package_directory / "package_manifest.json"),
        experiment_name=experiment_name,
    )
