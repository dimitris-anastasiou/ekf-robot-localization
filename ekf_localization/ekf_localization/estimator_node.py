"""Fuse timestamped body velocities with known map landmarks in ROS 2."""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformBroadcaster

from ekf_localization_msgs.msg import LandmarkObservationArray

from .ekf import ExtendedKalmanFilter


# ----------------------------------------------------------------------------------------------
# Acquisition time
# ----------------------------------------------------------------------------------------------

def stamp(message: Odometry | LandmarkObservationArray) -> int:
    """
    Preserve nanosecond precision until timestamps are differenced.

    Args:
        message: Timestamped odometry or landmark array.

    Returns:
        Acquisition time in integer nanoseconds.
    """
    # Read acquisition time instead of callback arrival time.
    return Time.from_msg(message.header.stamp).nanoseconds


# ----------------------------------------------------------------------------------------------
# ROS 2 estimator
# ----------------------------------------------------------------------------------------------

class Estimator(Node):
    """Hold each twist until the next odometry stamp, splitting intervals at observations."""


    def __init__(self) -> None:
        """
        Declare startup parameters and connect relative topics.
        """
        # Declare the three frame IDs and reject ambiguous transform trees.
        super().__init__('estimator')
        param = self.declare_parameter
        self.world = param('map_frame', 'map').value
        self.odom = param('odom_frame', 'odom').value
        self.base = param('base_frame', 'base_link').value
        frames = {self.world, self.odom, self.base}
        if len(frames) != 3 or any(not f or f.startswith('/') for f in frames):
            raise ValueError('Use three distinct nonempty frame names without leading slashes')

        # Load the pose, noise model and innovation gate.
        self.ekf = ExtendedKalmanFilter(
            param('initial_pose', [0.0, 0.0, 0.0]).value,
            param('initial_variance', [1.0, 1.0, 0.25]).value,
            param('process_variance_rate', [0.05, 0.05, 0.1]).value,
            param('measurement_variance', [0.1, 0.05]).value,
            param('gate', 0.0).value,
            param('integration', 'exact').value,
        )

        # Validate the timing and queue limits.
        self.max_gap = param('max_gap', 1.0).value
        depth = param('input_depth', 10).value
        if not math.isfinite(self.max_gap) or self.max_gap <= 0 or depth < 1:
            raise ValueError('Expected positive max_gap and input_depth')

        # Apply one input reliability policy to both subscriptions.
        reliable = param('reliable_inputs', False).value
        qos = QoSProfile(
            depth=depth, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT
        )

        # Start without a time anchor or queued observations.
        self.previous: Odometry | None = None
        self.pending: list[LandmarkObservationArray] = []

        # Connect the pose and optional transform outputs.
        self.tf = TransformBroadcaster(self) if param('publish_tf', False).value else None
        self.output = self.create_publisher(PoseWithCovarianceStamped, 'pose_estimate', 10)

        # Subscribe using relative names so launch remappings apply.
        self.create_subscription(Odometry, 'odom', self.on_odom, qos)
        self.create_subscription(LandmarkObservationArray, 'landmark_observations', self.on_landmarks, qos)


    # ----------------------------------------------------------------------------------------------
    # Landmark ingestion
    # ----------------------------------------------------------------------------------------------

    def on_landmarks(self, msg: LandmarkObservationArray) -> None:
        """
        Queue future observations until odometry brackets the measurement time.

        Args:
            msg: Map landmarks and base-relative measurements sharing one timestamp.
        """
        # Reject observations outside the configured map or clock domain.
        if msg.header.frame_id != self.world or msg.header.stamp.sec < 0:
            self.get_logger().warning('Ignoring invalid landmark frame or time')
            return

        # Apply simultaneous observations immediately and discard stale arrays.
        if self.previous is not None:
            if stamp(msg) < stamp(self.previous):
                self.get_logger().warning('Ignoring stale landmarks')
                return
            if stamp(msg) == stamp(self.previous):
                self._correct(msg)
                self._publish(self.previous)
                return

        # Keep the earliest future observations when the queue fills.
        self.pending.append(msg)
        self.pending.sort(key=stamp)
        if len(self.pending) > 100:
            self.pending.pop()
            self.get_logger().warning('Observation buffer full, dropped furthest future array')


    def _correct(self, msg: LandmarkObservationArray) -> None:
        """
        Apply independent observations sequentially at their acquisition time.

        Args:
            msg: Landmark array aligned with the current state.
        """
        # Correct one landmark at a time using the preceding posterior.
        for item in msg.observations:
            self.ekf.update((item.x, item.y), item.range, item.bearing)


    # ----------------------------------------------------------------------------------------------
    # Odometry and time alignment
    # ----------------------------------------------------------------------------------------------

    def on_odom(self, msg: Odometry) -> None:
        """
        Advance to each buffered observation before publishing at the new odometry stamp.

        Args:
            msg: Body twist and optional transform source in the configured frames.
        """
        # Check frames and reject invalid velocities before advancing the filter.
        twist = msg.twist.twist
        if (
            msg.header.frame_id != self.odom
            or msg.child_frame_id != self.base
            or msg.header.stamp.sec < 0
            or not math.isfinite(twist.linear.x)
            or not math.isfinite(twist.angular.z)
        ):
            self.get_logger().warning('Ignoring invalid odometry')
            return

        # Anchor the first interval and enforce increasing odometry time.
        end = stamp(msg)
        cursor = stamp(self.previous) if self.previous is not None else end
        if self.previous is not None and end <= cursor:
            self.get_logger().warning('Ignoring non-increasing odometry')
            return

        # Do not extrapolate stale commands over an outage.
        if (end - cursor) * 1e-9 > self.max_gap:
            self.get_logger().warning('Odometry gap exceeded max_gap, resuming at current time')
            cursor = end

        # Use the preceding twist until the new odometry timestamp.
        held = self.previous.twist.twist if self.previous is not None else twist

        # Split the prediction interval at each queued measurement time.
        while self.pending and stamp(self.pending[0]) <= end:
            sample = self.pending.pop(0)
            at = stamp(sample)
            if at < cursor:
                continue
            if at > cursor:
                self.ekf.predict(held.linear.x, held.angular.z, (at - cursor) * 1e-9)
            self._correct(sample)
            cursor = at

        # Propagate any remaining interval and publish the aligned estimate.
        if end > cursor:
            self.ekf.predict(held.linear.x, held.angular.z, (end - cursor) * 1e-9)
        self.previous = msg
        self._publish(msg)


    # ----------------------------------------------------------------------------------------------
    # Pose and transform publication
    # ----------------------------------------------------------------------------------------------

    def _publish(self, msg: Odometry) -> None:
        """
        Embed the planar covariance into ROS x, y, yaw rows and columns.

        Args:
            msg: Odometry defining the output time and optional transform.
        """
        # Stamp the map pose with the source odometry time.
        result = PoseWithCovarianceStamped()
        result.header.frame_id = self.world
        result.header.stamp = msg.header.stamp

        # Read the current planar estimate.
        x, y, yaw = self.ekf.state
        pose = result.pose.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

        # Preserve cross-covariances in the ROS six-axis layout.
        covariance = np.zeros((6, 6))
        covariance[np.ix_([0, 1, 5], [0, 1, 5])] = self.ekf.covariance
        result.pose.covariance = covariance.ravel().tolist()

        # Publish the estimate independently of TF availability.
        self.output.publish(result)
        if self.tf is not None:
            self._broadcast(msg)


    def _broadcast(self, msg: Odometry) -> None:
        """
        Compose map-to-base with inverse odom-to-base in SE(2).

        Args:
            msg: Time-aligned odometry pose of the base.
        """
        # Check the odometry translation and unit quaternion before broadcasting.
        pose = msg.pose.pose
        position, orientation = pose.position, pose.orientation
        norm = math.hypot(orientation.w, orientation.z, orientation.x, orientation.y)
        if not all(map(math.isfinite, (position.x, position.y, norm))) or abs(norm - 1) > 1e-3:
            self.get_logger().warning('Skipping TF for invalid odometry pose')
            return

        # Read the current planar estimate.
        x, y, yaw = self.ekf.state
        odom_yaw = math.atan2(
            2 * (orientation.w * orientation.z + orientation.x * orientation.y),
            norm**2 - 2 * (orientation.y**2 + orientation.z**2),
        )
        angle = yaw - odom_yaw

        # Assign map as the parent and odometry as the child frame.
        transform = TransformStamped()
        transform.header.frame_id = self.world
        transform.header.stamp = msg.header.stamp
        transform.child_frame_id = self.odom

        # Subtract the rotated odometry translation from the map position.
        offset = transform.transform.translation
        offset.x = float(x - math.cos(angle) * position.x + math.sin(angle) * position.y)
        offset.y = float(y - math.sin(angle) * position.x - math.cos(angle) * position.y)

        # Encode the relative yaw as a unit quaternion.
        rotation = transform.transform.rotation
        rotation.z, rotation.w = math.sin(angle / 2), math.cos(angle / 2)
        self.tf.sendTransform(transform)


# ----------------------------------------------------------------------------------------------
# Node lifecycle
# ----------------------------------------------------------------------------------------------

def main() -> None:
    """
    Spin the estimator until shutdown.
    """
    # Initialize the ROS context before creating subscriptions.
    rclpy.init()
    node = Estimator()

    # Run callbacks until shutdown and release the node on exit.
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
