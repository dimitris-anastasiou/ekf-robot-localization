"""Check installed launch defaults and custom configuration."""

import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node



pytestmark = pytest.mark.integration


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

        # Publish observations until the launched node reports a pose.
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
