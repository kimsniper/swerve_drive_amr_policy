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

import ast

from pathlib import Path

package = Path(__file__).parents[1]
node_source = (package / "swerve_drive_amr_policy" / "node.py").read_text(
    encoding="utf-8"
)

forbidden = (
    "create_publisher",
    "Publisher(",
    ".publish(",
    "TwistStamped",
    "geometry_msgs.msg import Twist",
)

for fragment in forbidden:
    if fragment in node_source:
        raise RuntimeError("Read-only contract violation: " + fragment)

required = (
    "create_subscription",
    "OfflinePolicyRunner",
    "build_observation_from_messages",
    "not published",
)

for fragment in required:
    if fragment not in node_source:
        raise RuntimeError("Missing read-only contract: " + fragment)

print("Read-only node contract passed.")

launch_source = (package / "launch" / "policy_inference.launch.py").read_text(
    encoding="utf-8"
)

launch_required = (
    "SWERVE_POLICY_PYTHON",
    "LaunchConfiguration",
    "\"rl_python\"",
    "OpaqueFunction",
    "ExecuteProcess",
    "\"swerve_drive_amr_policy.node\"",
)

for fragment in launch_required:
    if fragment not in launch_source:
        raise RuntimeError("Missing runtime launch contract: " + fragment)

node_tree = ast.parse(node_source)

shutdown_handler_found = False

for item in ast.walk(node_tree):
    if not isinstance(item, ast.ExceptHandler):
        continue

    if not isinstance(item.type, ast.Tuple):
        continue

    handled = {
        element.id for element in item.type.elts if isinstance(element, ast.Name)
    }

    if {"KeyboardInterrupt", "ExternalShutdownException"}.issubset(handled):
        shutdown_handler_found = True
        break

if not shutdown_handler_found:
    raise RuntimeError("Graceful shutdown handling is missing")

print("Runtime launch contract passed.")
