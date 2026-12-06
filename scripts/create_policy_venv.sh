#!/usr/bin/env bash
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
set -e
set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
VENV_PATH="$PACKAGE_ROOT/.venv"

source /opt/ros/humble/setup.bash

python3 -m venv --system-site-packages "$VENV_PATH"
"$VENV_PATH/bin/python3" -m pip install --upgrade pip
"$VENV_PATH/bin/python3" -m pip install "setuptools>=30.3.0,<80"
"$VENV_PATH/bin/python3" -m pip install -r "$PACKAGE_ROOT/requirements.txt"

"$VENV_PATH/bin/python3" -c "import rclpy, numpy, torch, stable_baselines3; print(\"Policy runtime ready\")"

printf "\nPolicy Python: %s\n" "$VENV_PATH/bin/python3"
printf "Run: export SWERVE_POLICY_PYTHON=%q\n" "$VENV_PATH/bin/python3"
