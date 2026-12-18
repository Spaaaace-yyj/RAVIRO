from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    default = Path(get_package_share_directory('raviro')) / 'config' / 'sim.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(default)),
        Node(package='raviro', executable='raviro_node', name='raviro',
             parameters=[LaunchConfiguration('config')], output='screen'),
    ])
