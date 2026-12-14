"""Launch one configurable estimator per robot namespace."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """
    Expose topic remappings, namespace and the estimator parameter file.

    Returns:
        Launch arguments and a single estimator action using the installed configuration by default.
    """
    # Resolve default topics and the installed parameter file.
    topics = ['odom', 'landmark_observations', 'pose_estimate']
    config = PathJoinSubstitution([FindPackageShare('ekf_localization'), 'config', 'ekf.yaml'])

    # Expose each relative topic as an independent launch argument.
    return LaunchDescription(
        [
            DeclareLaunchArgument('namespace', default_value=''),
            DeclareLaunchArgument('params_file', default_value=config),
            *[DeclareLaunchArgument(topic, default_value=topic) for topic in topics],
            Node(
                package='ekf_localization',
                executable='estimator',
                namespace=LaunchConfiguration('namespace'),
                parameters=[LaunchConfiguration('params_file')],
                remappings=[(topic, LaunchConfiguration(topic)) for topic in topics],
                output='screen',
            ),
        ]
    )
