# Copyright 2015 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Verify exact headers on package-authored files."""

from pathlib import Path


PACKAGE_ROOT = Path(__file__).parents[1]

EXPECTED_HEADER = (
    '# Copyright 2026 Mezael Docoy\n'
    '#\n'
    '# Licensed under the Apache License, Version 2.0 '
    '(the "License");\n'
    '# you may not use this file except in compliance '
    'with the License.\n'
    '# You may obtain a copy of the License at\n'
    '#\n'
    '#     https://www.apache.org/licenses/LICENSE-2.0\n'
    '#\n'
    '# Unless required by applicable law or agreed to '
    'in writing, software\n'
    '# distributed under the License is distributed '
    'on an "AS IS" BASIS,\n'
    '# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, '
    'either express or implied.\n'
    '# See the License for the specific language '
    'governing permissions and\n'
    '# limitations under the License.\n'
)

AUTHORED_FILES = (
    'setup.py',
    'launch/policy_inference.launch.py',
    'swerve_drive_amr_policy/__init__.py',
    'swerve_drive_amr_policy/adapters.py',
    'swerve_drive_amr_policy/lidar.py',
    'swerve_drive_amr_policy/model_package.py',
    'swerve_drive_amr_policy/node.py',
    'swerve_drive_amr_policy/normalization.py',
    'swerve_drive_amr_policy/observation.py',
    'swerve_drive_amr_policy/package_policy.py',
    'swerve_drive_amr_policy/policy_inference_node.py',
    'swerve_drive_amr_policy/policy_runner.py',
    'swerve_drive_amr_policy/reference_path.py',
    'swerve_drive_amr_policy/resources.py',
    'swerve_drive_amr_policy/validation.py',
    'test/test_adapters.py',
    'test/test_bundled_model.py',
    'test/test_read_only_contract.py',
    'test/test_runtime_foundations.py',
    'test/test_standalone_runtime.py',
)


def test_copyright():
    """Verify the required header on authored files."""
    for relative in AUTHORED_FILES:
        source = (
            PACKAGE_ROOT / relative
        ).read_text(encoding='utf-8')

        assert source.startswith(
            EXPECTED_HEADER
        ), relative
