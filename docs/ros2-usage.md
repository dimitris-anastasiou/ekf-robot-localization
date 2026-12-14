# ROS 2 Usage

Connect the estimator to a planar robot. See [architecture](architecture.md), [Python usage](standalone/standalone_usage.md) and [ROS tests](testing.md).


---



## Table of Contents

- [Check the interface](#check-the-interface)
- [Bringup](#bringup)
- [Contract](#contract)
- [Parameters](#parameters)
- [Migration](#migration)
- [Important Notes](#important-notes)


---



## Check the interface

With the [default launch](../README.md#launch) running and no other input publishers, run in a second terminal. Start the echo first so it receives the volatile output.

```bash
cd ~/ekf_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /pose_estimate --once &
ros2 topic pub --once -w 1 /odom nav_msgs/msg/Odometry \
  '{header: {stamp: {sec: 1}, frame_id: odom}, child_frame_id: base_link, twist: {twist: {linear: {x: 1.0}}}}'
wait
ros2 topic pub --once -w 1 /landmark_observations ekf_localization_msgs/msg/LandmarkObservationArray \
  '{header: {stamp: {sec: 1}, frame_id: map}, observations: [{x: 5.0, y: 0.0, range: 4.0, bearing: 0.0}]}'
```

The first pose is the configured prior. The same-stamp observation moves x toward 1 m. Keep a continuous echo running to see both messages.


---



## Bringup

From the built workspace, copy the [default YAML](../ekf_localization/config/ekf.yaml) and customize it before launching.

```bash
cd ~/ekf_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
cp src/ekf-robot-localization/ekf_localization/config/ekf.yaml robot_1.yaml
ros2 launch ekf_localization localization.launch.py namespace:=robot_1 \
  params_file:="$PWD/robot_1.yaml" odom:=wheel/odom \
  landmark_observations:=perception/landmarks pose_estimate:=localization/pose
```

The odometry subscription now resolves to `/robot_1/wheel/odom`. In a Python bringup launch description use `launch_ros.actions.Node` with package `ekf_localization`, executable `estimator` and the same namespace, parameters and remappings. Frame IDs are independent of topic namespaces. Assign unique frames per robot on shared TF trees.


---



## Contract

| Relative topic | ROS 2 type | Contract |
| --- | --- | --- |
| `odom` | `nav_msgs/msg/Odometry` | Input body twist and timestamp. Pose is used only for optional TF. |
| `landmark_observations` | `ekf_localization_msgs/msg/LandmarkObservationArray` | Input known map points paired with base-relative ranges and bearings. |
| `pose_estimate` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Output map pose and planar covariance. |

A detector adapter must identify each landmark, look up its map coordinates and transform observations to the robot base. The filter does not estimate the map or associate detections. With only odometry it performs dead reckoning.

- `odom` requires `header.frame_id = odom_frame` and `child_frame_id = base_frame`. Supply `twist.twist.linear.x` in m/s and `angular.z` in rad/s. Twist covariance is ignored. The filter uses configured process noise.
- `landmark_observations` requires `header.frame_id = map_frame`. Each observation pairs known `x,y` in map metres with `range` in metres and `bearing` in radians counterclockwise from base +x toward +y. For AprilTags, use the ID to retrieve a surveyed point, transform the detected point into the base frame at acquisition, then compute `hypot(x,y)` and `atan2(y,x)` there. Send one array per acquisition.
- Both streams need synchronized nonnegative acquisition timestamps. The first odometry stamp anchors the prior. Each twist is held until the next stamp. Intermediate arrays are sorted and fused when that next odometry arrives. The buffer retains the earliest 100 future arrays. Same-stamp corrections republish immediately. Older scans and non-increasing odometry are discarded. Restart after a backward clock reset. For delayed perception, buffer odometry upstream so observations arrive before the estimator advances past them.
- `pose_estimate` uses the odometry timestamp and map frame. Only x, y and yaw (indices 0, 1, 5) are estimated. Ignore the zero entries for z, roll and pitch. Output QoS is reliable, volatile, depth 10.
- Enable TF only if this node owns `map → odom`. Supply a valid planar odometry pose and unit quaternion consistent with the external `odom → base_link` transform. Invalid poses suppress TF. Avoid feeding the estimate back as odometry.


---



## Parameters

Set at startup in YAML. Restart to apply changes.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `map_frame`, `odom_frame`, `base_frame` | map, odom, base_link | Distinct frame IDs without leading slashes |
| `publish_tf` | false | Broadcast map to odom |
| `initial_pose` | [0, 0, 0] | x, y, yaw in m, m, rad |
| `initial_variance` | [1, 1, 0.25] | Diagonal prior in m², m², rad² |
| `process_variance_rate` | [0.05, 0.05, 0.1] | Diagonal variance added per second, same ordering |
| `measurement_variance` | [0.1, 0.05] | Positive range and bearing variances in m² and rad² |
| `integration` | `exact` | Use `euler` to translate along the initial heading during each interval. |
| `gate` | 0.0 | Squared Mahalanobis threshold, zero disables. 5.991 is the nominal 95% cutoff for two Gaussian residuals. |
| `max_gap` | 1.0 | Above this many seconds, retain pose and covariance, discard intervening scans and resume at the new stamp. |
| `input_depth`, `reliable_inputs` | 10, false | Volatile keep-last QoS. Default best effort accepts either publisher reliability. |


---



## Migration

The old `state_estimator_msgs` types are external and wire-incompatible. Replace `/sensor_data` with the two inputs above and consume `/pose_estimate` instead of `/robot_pose_estimate`. For a legacy bridge, map `vel_trans` and `vel_ang` to twist, and `readings[].landmark.x/y`, `range` and `bearing` to the new observations. Align twist timestamps to the **start** of each interval.


---



> ## IMPORTANT NOTES
>
> Check timing and frame conventions before tuning. After a long outage the retained covariance may understate uncertainty. Reinitialize if the robot moved substantially.
