#!/usr/bin/env python3
"""启动 tower_check，加载 WLR-716-Mini 参数。

驱动节点不在这个包里：先把 WLR 驱动的 LaserScan 话题 remap 成
/scan_low、/scan_high（或改 config/tower_check_wlr716.yaml 的 topic）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mini_car_control')
    params = os.path.join(share, 'config', 'tower_check_wlr716.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('team', default_value='red',
                              description='red / blue'),
        DeclareLaunchArgument('only_spots', default_value='',
                              description='逗号分隔；空=配置表里的全部建塔处'),
        Node(
            package='mini_car_control',
            executable='tower_check',
            name='tower_check',
            output='screen',
            parameters=[params, {
                'team': LaunchConfiguration('team'),
                'only_spots': LaunchConfiguration('only_spots'),
            }],
        ),
    ])
