# Extended Kalman Filter for Landmark-Based Mobile Robot Localization

Estimate a planar robot’s position and heading from forward speed, yaw rate and observations of **known landmarks**. Run the estimator as a ROS 2 node or import the NumPy filter in a Python application.

## Original ROS 2 demonstration

[![Watch the original ROS 2 localization demonstration on YouTube](https://img.youtube.com/vi/xmrllcgkuGU/0.jpg)](https://www.youtube.com/watch?v=xmrllcgkuGU)

The video shows the [original implementation](https://github.com/dimitris-anastasiou/ekf-robot-localization/tree/0156b56) in an external simulator. This repository supplies the estimator and message definitions. Bring your own odometry, landmark map and perception pipeline.

## Integration at a glance

| Relative topic | ROS 2 type | Contract |
| --- | --- | --- |
| `odom` | `nav_msgs/msg/Odometry` | Input body twist and timestamp. Pose is used only for optional TF. |
| `landmark_observations` | `ekf_localization_msgs/msg/LandmarkObservationArray` | Input known map points paired with base-relative ranges and bearings. |
| `pose_estimate` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Output map pose and planar covariance. |

A detector adapter must identify each landmark, look up its map coordinates and transform observations to the robot base. The filter does not estimate the map or associate detections. With only odometry it performs dead reckoning.

## Build and run

Use Ubuntu 24.04 with ROS 2 Jazzy, colcon, Git and initialized rosdep. Start in a fresh shell outside any Python virtual environment.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ekf_ws/src
cd ~/ekf_ws
git clone https://github.com/dimitris-anastasiou/ekf-robot-localization.git src/ekf-robot-localization
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to ekf_localization
source install/setup.bash
ros2 launch ekf_localization localization.launch.py
```

The node waits for valid odometry. [Try a single pose update](docs/ros2.md#check-the-interface) or [use Python without ROS](docs/standalone.md).

## Documentation

- [ROS 2 integration, parameters and migration](docs/ros2.md)
- [Standalone Python API](docs/standalone.md)
- [Architecture and equations](docs/architecture.md)
- [Core tests and coverage](docs/testing.md) · [ROS 2 integration tests](docs/ros2-testing.md)

[MIT license](LICENSE)
