"""Exercise generated messages, namespaced DDS topics and TF in a real ROS graph."""

import math
import signal
import subprocess
import time
from collections.abc import Callable
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from ekf_localization.estimator_node import Estimator
from ekf_localization_msgs.msg import LandmarkObservation, LandmarkObservationArray


# ----------------------------------------------------------------------------------------------
# Message transport and time alignment
# ----------------------------------------------------------------------------------------------

def test_graph() -> None:
    """
    Check timestamp alignment, correction, TF composition and stale rejection.
    """
    # Start a namespaced graph with a remapped odometry input and enabled TF.
    rclpy.init(args=['--ros-args', '-r', '__ns:=/robot_1', '-r', 'odom:=wheel/odom', '-p', 'publish_tf:=true'])
    estimator = Estimator()
    client = Node('probe')

    # Create independent input publishers and output probes.
    odom = client.create_publisher(Odometry, '/robot_1/wheel/odom', 10)
    landmarks = client.create_publisher(LandmarkObservationArray, '/robot_1/landmark_observations', 10)
    poses = []
    frames = []
    pose_sub = client.create_subscription(PoseWithCovarianceStamped, '/robot_1/pose_estimate', poses.append, 10)
    tf_sub = client.create_subscription(TFMessage, '/tf', frames.append, 10)

    def wait(condition: Callable[[], object]) -> None:
        """
        Process callbacks until the requested graph condition holds.

        Args:
            condition: Predicate returning a truthy value when discovery or delivery completes.
        """
        # Limit the wait so a missing endpoint fails the test.
        deadline = time.monotonic() + 10
        while not condition():
            assert time.monotonic() < deadline
            rclpy.spin_once(estimator, timeout_sec=0.01)
            rclpy.spin_once(client, timeout_sec=0.01)

    try:
        # Wait for all endpoints before publishing volatile messages.
        wait(
            lambda: (
                odom.get_subscription_count()
                and landmarks.get_subscription_count()
                and pose_sub.get_publisher_count()
                and tf_sub.get_publisher_count()
            )
        )

        # Prepare a forward twist in the expected base frame.
        msg = Odometry(child_frame_id='base_link')
        msg.header.frame_id = 'odom'
        msg.header.stamp.sec = 1
        msg.twist.twist.linear.x = 1.0
        msg.pose.pose.position.x = 2.0
        msg.pose.pose.orientation.w = 1.0

        # Submit odometry and wait for the corresponding estimate.
        odom.publish(msg)
        wait(lambda: poses and frames)
        assert poses[0].header.frame_id == 'map'
        assert poses[0].pose.covariance[35] == 0.25

        # Verify the map-to-odometry translation at the initial pose.
        tf = frames[0].transforms[0]
        assert (tf.header.frame_id, tf.child_frame_id) == ('map', 'odom')
        assert tf.transform.translation.x == -2.0

        # Queue a scan halfway through the next second.
        scan = LandmarkObservationArray(observations=[LandmarkObservation(x=5.0, range=4.0, bearing=0.0)])
        scan.header.frame_id = 'map'
        scan.header.stamp.sec = 1
        scan.header.stamp.nanosec = 500000000
        landmarks.publish(scan)
        wait(lambda: estimator.pending)

        # Advance odometry to bracket the queued scan.
        msg.header.stamp.sec = 2

        # Submit odometry and wait for the corresponding estimate.
        odom.publish(msg)
        wait(lambda: len(poses) == 2)

        # Compare the corrected pose and covariance with the analytical solution.
        result = poses[-1]
        assert result.header.stamp == msg.header.stamp
        assert result.pose.pose.position.x == pytest.approx(1 + 0.5 * 1.025 / 1.125)
        assert result.pose.covariance[11] == result.pose.covariance[31] != 0

        # Verify stale inputs leave the state unchanged.
        prior = estimator.ekf.state.copy()
        estimator.on_landmarks(scan)
        estimator.on_odom(msg)
        assert (prior == estimator.ekf.state).all()

        # Skip propagation across a gap larger than the configured limit.
        msg.header.stamp.sec = 5
        estimator.on_odom(msg)
        assert (prior == estimator.ekf.state).all()

        # Apply a correction at the current odometry time.
        scan.header.stamp.sec = 5
        scan.header.stamp.nanosec = 0
        estimator.on_landmarks(scan)
        assert estimator.ekf.state[0] < prior[0]
        assert math.isfinite(estimator.ekf.state[2])
    finally:
        # Release both graph participants and the context.
        client.destroy_node()
        estimator.destroy_node()
        rclpy.shutdown()


# ----------------------------------------------------------------------------------------------
# Installed launch configurations
# ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize('custom', [False, True])
def test_launch(tmp_path: Path, custom: bool) -> None:
    """
    Exercise the installed entry point, parameter file, namespace and launch remaps.

    Args:
        tmp_path: Pytest directory for the temporary parameter file.
        custom: Select namespaced remappings and a nonzero initial pose.
    """
    # Write an identifiable initial pose for the custom launch.
    config = tmp_path / 'robot.yaml'
    config.write_text('/**:\n  ros__parameters:\n    initial_pose: [2.5, 0.0, 0.0]\n')

    # Connect the probe to the topics selected for this launch.
    rclpy.init()
    probe = Node('launch_probe')
    publisher = probe.create_publisher(Odometry, '/demo/wheel' if custom else '/odom', 10)
    poses = []
    probe.create_subscription(
        PoseWithCovarianceStamped, '/demo/result' if custom else '/pose_estimate', poses.append, 10
    )

    # Start the installed launch file in an independent process group.
    process = subprocess.Popen(
        [
            'ros2',
            'launch',
            'ekf_localization',
            'localization.launch.py',
            *(['namespace:=demo', 'odom:=wheel', 'pose_estimate:=result', f'params_file:={config}'] if custom else []),
        ],
        start_new_session=True,
    )
    try:
        # Prepare a forward twist in the expected base frame.
        msg = Odometry(child_frame_id='base_link')
        msg.header.frame_id = 'odom'

        # Bound discovery and verify the configured initial pose.
        deadline = time.monotonic() + 20
        while not poses:
            assert process.poll() is None and time.monotonic() < deadline
            msg.header.stamp.nanosec += 1
            publisher.publish(msg)
            rclpy.spin_once(probe, timeout_sec=0.1)
        assert poses[0].pose.pose.position.x == (2.5 if custom else 0.0)
    finally:
        # Stop the probe and the launch process even on failure.
        probe.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=15)
