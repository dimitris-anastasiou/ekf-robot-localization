# Extended Kalman Filter for Landmark-Based Mobile Robot Localization

`ekf_localization` estimates planar position and heading from body velocity and observations of known landmarks. The companion `ekf_localization_msgs` package defines the observations exchanged between perception and the ROS 2 estimator.

- **Prediction** integrates forward speed and yaw rate from `nav_msgs/msg/Odometry`.
- **Correction** uses timestamped range and bearing observations with optional outlier rejection.
- **Output** provides `geometry_msgs/msg/PoseWithCovarianceStamped` and an optional `map → odom` transform.

Your stack supplies odometry, detection and landmark associations. The estimator does not build a map or run a simulator. For Python without a ROS 2 install prefix, see [Standalone Usage](docs/standalone/standalone_usage.md).

| Document | Contents |
|---|---|
| [Architecture](docs/architecture.md) | Data flow, equations and assumptions |
| [ROS 2 Usage](docs/ros2-usage.md) | Interfaces, timestamps, parameters and migration |
| [ROS 2 Testing](docs/testing.md) | Package tests, launch checks and coverage |
| [Standalone Usage](docs/standalone/standalone_usage.md) | Python installation and filter API |
| [Standalone Testing](docs/standalone/standalone_testing.md) | Numerical regressions and coverage |


---



## Table of Contents

- [Original ROS 2 Demonstration](#original-ros-2-demonstration)
- [Installation & Setup](#installation--setup)
  - [Dependencies](#dependencies)
  - [Building the Package](#building-the-package)
- [Usage](#usage)
  - [Launch](#launch)
- [Important Notes](#important-notes)


---



## Original ROS 2 Demonstration

[![Watch the original ROS 2 localization demonstration on YouTube](https://img.youtube.com/vi/xmrllcgkuGU/0.jpg)](https://www.youtube.com/watch?v=xmrllcgkuGU)

The video shows the [original implementation](https://github.com/dimitris-anastasiou/ekf-robot-localization/tree/0156b56) in an external simulator.


---



## Installation & Setup


### Dependencies

Use Bash on Ubuntu 24.04 with ROS 2 Jazzy, `colcon`, Git and `rosdep`. Start outside a Python virtual environment. For a new workspace, run

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ekf_ws/src
cd ~/ekf_ws
git clone https://github.com/dimitris-anastasiou/ekf-robot-localization.git src/ekf-robot-localization
# To review an open dev branch, uncomment the next line before building.
# git -C src/ekf-robot-localization switch --track origin/dev
```

From the workspace root, run `sudo rosdep init` once if the machine has never been initialized. Install the dependencies declared in both package manifests.

```bash
rosdep update &&
rosdep install --from-paths src --ignore-src -r -y
```


### Building the Package

From the same workspace root, build the messages and estimator together.

```bash
colcon build --packages-up-to ekf_localization &&
source install/setup.bash
```


---



## Usage


### Launch

From the workspace root with the overlay sourced, start the estimator.

```bash
ros2 launch ekf_localization localization.launch.py
```

The node waits for valid odometry. See [ROS 2 Usage](docs/ros2-usage.md#check-the-interface) for a first update, [Standalone Usage](docs/standalone/standalone_usage.md) for the Python API and [Architecture](docs/architecture.md) for the model. [MIT license](LICENSE).


---



> ## IMPORTANT NOTES
>
> Without landmark observations the estimate follows dead reckoning. Enable TF only when this node owns the map-to-odometry transform.
