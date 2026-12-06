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

"""Model package validation utilities."""

import hashlib
import json
from pathlib import Path

REQUIRED_FILES = ("model.zip", "normalization.pkl", "package_manifest.json")


def _sha256(path):
    digest = hashlib.sha256()

    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)

    return digest.hexdigest()


def read_model_package_manifest(path):
    """Read the model package manifest."""
    package_directory = Path(path).resolve()
    manifest_path = package_directory / "package_manifest.json"

    if not manifest_path.is_file():
        raise FileNotFoundError(
            "Model package manifest is missing: " f"{manifest_path}"
        )

    with manifest_path.open("r", encoding="utf-8") as stream:
        manifest = json.load(stream)

    if not isinstance(manifest, dict):
        raise ValueError("Model package manifest must be an object")

    experiment_name = manifest.get("experiment_name")

    if not isinstance(experiment_name, str) or not experiment_name:
        raise ValueError("Model package manifest must contain " "an experiment_name")

    return manifest


def _manifest_hashes(manifest):
    for key in ("sha256", "hashes", "file_hashes", "checksums"):
        value = manifest.get(key)

        if isinstance(value, dict):
            return value

    files = manifest.get("files")

    if isinstance(files, dict):
        result = {}

        for name, metadata in files.items():
            if isinstance(metadata, str):
                result[name] = metadata
            elif isinstance(metadata, dict):
                digest = metadata.get("sha256")

                if isinstance(digest, str):
                    result[name] = digest

        if result:
            return result

    if isinstance(files, list):
        result = {}

        for item in files:
            if not isinstance(item, dict):
                continue

            name = item.get("name")
            digest = item.get("sha256")

            if isinstance(name, str) and isinstance(digest, str):
                result[name] = digest

        if result:
            return result

    return {}


def validate_model_package(path):
    """Validate a model package."""
    package_directory = Path(path).resolve()

    if not package_directory.is_dir():
        raise FileNotFoundError(
            "Model package directory is missing: " f"{package_directory}"
        )

    for filename in REQUIRED_FILES:
        file_path = package_directory / filename

        if not file_path.is_file():
            raise FileNotFoundError("Model package file is missing: " f"{file_path}")

    manifest = read_model_package_manifest(package_directory)
    hashes = _manifest_hashes(manifest)

    for filename, expected in hashes.items():
        file_path = package_directory / filename

        if not file_path.is_file():
            raise FileNotFoundError(
                "Hashed model package file is missing: " f"{file_path}"
            )

        if not isinstance(expected, str):
            raise ValueError("Model package hash must be a string: " f"{filename}")

        actual = _sha256(file_path)

        if actual.lower() != expected.lower():
            raise ValueError("Model package hash mismatch: " f"{filename}")

    return manifest
