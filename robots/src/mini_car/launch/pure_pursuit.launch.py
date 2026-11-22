"""只启动跟踪器；先启动场馆和小车，再通过 publish_path 输入坐标。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {'pose_source': 'odom', 'frame': 'nuwa_field', 'use_sim_time': 'true',
                'lookahead': '0.5', 'max_speed': '0.4', 'max_angular': '0.8'}
    parameters = {key: ParameterValue(LaunchConfiguration(key), value_type=(
        bool if key == 'use_sim_time' else str if key in ('pose_source', 'frame') else float))
                  for key in defaults}
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        Node(package='mini_car_control', executable='pure_pursuit',
             parameters=[parameters], output='screen'),
    ])
