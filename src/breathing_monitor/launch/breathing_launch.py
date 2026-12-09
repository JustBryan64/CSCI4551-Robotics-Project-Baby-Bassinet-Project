from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('show_graph', default_value='true'),
        Node(
            package='breathing_monitor',
            executable='radar_sim',
            name='radar_sim'
        ),
        Node(
            package='breathing_monitor',
            executable='breathing_estimator',
            name='breathing_estimator'
        ),
        Node(
            package='breathing_monitor',
            executable='alert_stub',
            name='alert_stub'
        ),
        Node(
            package='rqt_graph',
            executable='rqt_graph',
            name='rqt_graph',
            condition=IfCondition(LaunchConfiguration('show_graph')),
        ),
    ])
