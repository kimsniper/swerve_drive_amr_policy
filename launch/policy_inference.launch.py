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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration


def parameter_argument(name):
    """Return one ROS parameter command fragment."""
    return ["-p", [name, ":=", LaunchConfiguration(name)]]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            "model_package",
            default_value="",
            description=(
                "Optional model package override. " "Empty uses the bundled model."
            ),
        ),
        DeclareLaunchArgument(
            "rl_python",
            default_value=EnvironmentVariable(
                "SWERVE_POLICY_PYTHON", default_value="python3"
            ),
            description=(
                "Python interpreter containing the " "RL deployment dependencies."
            ),
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("odometry_topic", default_value="/odometry/filtered"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument(
            "reference_path_topic", default_value="/policy/reference_path"
        ),
        DeclareLaunchArgument("goal_topic", default_value="/policy/goal_pose"),
        DeclareLaunchArgument("policy_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_footprint"),
        DeclareLaunchArgument("scan_frame", default_value="lidar_link"),
        DeclareLaunchArgument("inference_rate", default_value="10.0"),
        DeclareLaunchArgument("input_timeout", default_value="0.5"),
    ]

    def launch_policy(context):
        command = [
            LaunchConfiguration("rl_python").perform(context),
            "-m",
            "swerve_drive_amr_policy.node",
            "--ros-args",
            "-r",
            "__node:=policy_inference",
        ]

        model_package = LaunchConfiguration("model_package").perform(context)

        if model_package:
            command.extend(["-p", "model_package:=" + model_package])

        for parameter_name in (
            "use_sim_time",
            "odometry_topic",
            "scan_topic",
            "reference_path_topic",
            "goal_topic",
            "policy_frame",
            "base_frame",
            "scan_frame",
            "inference_rate",
            "input_timeout",
        ):
            value = LaunchConfiguration(parameter_name).perform(context)

            command.extend(["-p", parameter_name + ":=" + value])

        return [ExecuteProcess(cmd=command, output="screen")]

    return LaunchDescription(arguments + [OpaqueFunction(function=launch_policy)])
