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
def main():
    print('Hi from swerve_drive_amr_policy.')


if __name__ == '__main__':
    main()


def main(args=None):
    """Run the policy inference node."""
    from swerve_drive_amr_policy.node import main as run_policy_inference

    return run_policy_inference(args=args)
