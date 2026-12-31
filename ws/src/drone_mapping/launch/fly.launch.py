"""Terbang mengikuti rute di config/world_<nama>.yaml."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    world = LaunchConfiguration('world').perform(context)
    speed = float(LaunchConfiguration('speed').perform(context))
    config = Path(get_package_share_directory('drone_mapping')) / 'config'
    return [Node(package='drone_mapping', executable='pilot', output='screen', parameters=[{
        'use_sim_time': True, 'world': str(config / f'world_{world}.yaml'), 'speed': speed}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='gudang', description='pakai nilai yang sama dengan sim'),
        DeclareLaunchArgument('speed', default_value='2.0', description='m/s; di 1 m/s VIO justru lebih meleset'),
        OpaqueFunction(function=setup),
    ])
