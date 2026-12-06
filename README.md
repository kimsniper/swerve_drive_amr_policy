# Swerve Drive AMR Policy

Standalone ROS 2 Humble package for running the trained
swerve-drive AMR policy.

The repository root is also the `swerve_drive_amr_policy`
ROS 2 package. It remains separate from the AMR ROS 2
application, the swerve controller, and the RL project.

## Current safety boundary

The current node is read-only. It subscribes to robot and
navigation inputs, creates the trained policy observation,
runs deterministic PPO inference, and logs predicted velocity.

It does not create a velocity publisher, command Gazebo, or
command physical hardware.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- colcon and rosdep
- the policy-owned inference virtual environment
- a validated packaged policy such as `swerve-amr-navigation-v1`

## Expected workspace layout

```text
~/swerve_drive_amr_ws/src/
├── swerve_drive_amr_policy/
├── swerve_drive_amr_ros2/
└── swerve_drive_controller/
```

## Install dependencies

```bash
source /opt/ros/humble/setup.bash
cd ~/swerve_drive_amr_ws
rosdep install --from-paths src/swerve_drive_amr_policy --ignore-src --rosdistro humble -y
```

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/swerve_drive_amr_ws
colcon build --base-paths src/swerve_drive_amr_policy --packages-select swerve_drive_amr_policy --symlink-install
source install/setup.bash
```

The repository `.gitignore` excludes `build/`, `install/`,
`log/`, Python bytecode, package metadata, and test caches.

## Configure the policy runtime

Create the package-owned inference environment once:

```bash
cd ~/swerve_drive_amr_ws/src/swerve_drive_amr_policy
./scripts/create_policy_venv.sh
```

The script creates `.venv` with ROS 2 system packages available and
installs the inference-only dependencies from `requirements.txt`.

Configure the interpreter in each terminal:

```bash
export SWERVE_POLICY_PYTHON="$HOME/swerve_drive_amr_ws/src/swerve_drive_amr_policy/.venv/bin/python3"
```

The private training repository is not required.
## Run

```bash
source /opt/ros/humble/setup.bash
source ~/swerve_drive_amr_ws/install/setup.bash
export SWERVE_POLICY_PYTHON="$HOME/swerve_drive_amr_ws/src/swerve_drive_amr_policy/.venv/bin/python3"
ros2 launch swerve_drive_amr_policy policy_inference.launch.py
```

The bundled `swerve-amr-navigation-v1` model is selected automatically. The
node waits until all required inputs are available and fresh. A
successful prediction is logged as `not published`.

## Required subscriptions

| Topic | Message type |
|---|---|
| `/odometry/filtered` | `nav_msgs/msg/Odometry` |
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/policy/reference_path` | `nav_msgs/msg/Path` |
| `/policy/goal_pose` | `geometry_msgs/msg/PoseStamped` |

## Frame contract

| Input | Default frame |
|---|---|
| Odometry pose, path, and goal | `odom` |
| Odometry twist | `base_footprint` |
| LiDAR scan | `lidar_link` |

Inputs with mismatched frames are rejected.

## Launch arguments

- `model_package`: optional override; empty uses the bundled model
- `rl_python`: defaults to `$SWERVE_POLICY_PYTHON`
- `use_sim_time`: defaults to `true`
- `odometry_topic`: defaults to `/odometry/filtered`
- `scan_topic`: defaults to `/scan`
- `reference_path_topic`: defaults to `/policy/reference_path`
- `goal_topic`: defaults to `/policy/goal_pose`
- `policy_frame`: defaults to `odom`
- `base_frame`: defaults to `base_footprint`
- `scan_frame`: defaults to `lidar_link`
- `inference_rate`: defaults to `10.0` Hz
- `input_timeout`: defaults to `0.5` seconds

List all arguments:

```bash
ros2 launch swerve_drive_amr_policy policy_inference.launch.py --show-args
```

## Validate

From the repository root:

```bash
source /opt/ros/humble/setup.bash
export SWERVE_POLICY_PYTHON="$HOME/swerve_drive_amr_ws/src/swerve_drive_amr_policy/.venv/bin/python3"
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" "$SWERVE_POLICY_PYTHON" test/test_adapters.py
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" "$SWERVE_POLICY_PYTHON" test/test_read_only_contract.py
```

Inspect the installed package:

```bash
ros2 pkg prefix swerve_drive_amr_policy
ros2 pkg executables swerve_drive_amr_policy
ros2 node info /policy_inference
```

The live node must have four required subscriptions and no
velocity-command publisher.

## Troubleshooting

If `stable_baselines3` or `torch` cannot be imported, recreate the
policy-owned environment:

```bash
cd ~/swerve_drive_amr_ws/src/swerve_drive_amr_policy
rm -rf .venv
./scripts/create_policy_venv.sh
```

If `rclpy` cannot be imported, source ROS 2 Humble before
launching the node.

For missing or stale inputs, inspect the four required topics.
For frame mismatch errors, verify `odom`, `base_footprint`, and
`lidar_link`. For model-loading errors, verify the packaged
policy contains the PPO model and saved normalization data.

## License

Apache-2.0. See [LICENSE](LICENSE).
