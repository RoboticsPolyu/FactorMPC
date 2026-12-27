from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('factor_mpc_ctrl'), 'config', 'factor_mpc.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('odom', default_value='/vicon/odom'),
        Node(package='factor_mpc_ctrl', executable='controller', output='screen',
             parameters=[LaunchConfiguration('config')],
             remappings=[('/vicon/odom', LaunchConfiguration('odom'))]),
    ])
