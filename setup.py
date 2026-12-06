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
from glob import glob
from setuptools import find_packages, setup

package_name = 'swerve_drive_amr_policy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        (
            'share/' + package_name + '/models/swerve-amr-navigation-v1',
            glob('models/swerve-amr-navigation-v1/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mezael Docoy',
    maintainer_email='kim1991mail@gmail.com',
    description='Read-only ROS 2 bridge for packaged swerve-drive policy inference.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'policy_inference_node = swerve_drive_amr_policy.policy_inference_node:main'
        ]
    },
)
