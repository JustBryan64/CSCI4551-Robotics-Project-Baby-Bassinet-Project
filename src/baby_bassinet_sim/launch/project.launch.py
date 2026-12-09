from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    project = Path(get_package_share_directory('baby_bassinet_sim'))
    turtlebot = Path(get_package_share_directory('turtlebot3_gazebo'))
    gazebo = Path(get_package_share_directory('ros_gz_sim'))
    world = PathJoinSubstitution([str(project / 'worlds'), LaunchConfiguration('world')])
    try:
        arm_resources = [AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            str(Path(get_package_share_directory('open_manipulator_description')).parent))]
    except PackageNotFoundError:
        arm_resources = []

    def include(package, filename, arguments=(), condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / 'launch' / filename)),
            launch_arguments=arguments,
            condition=condition,
        )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz'),
        DeclareLaunchArgument('arm', default_value='true',
                              description='Add the OpenMANIPULATOR-X arm beside the crib'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='Start sensing and decision nodes with Gazebo'),
        DeclareLaunchArgument('gui_args', default_value='', description='Extra Gazebo GUI arguments'),
        DeclareLaunchArgument(
            'world',
            default_value='bassinet.sdf',
            choices=['bassinet.sdf', 'bassinet_obstructed.sdf'],
            description='Choose whether the baby starts with its face covered.',
        ),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(turtlebot / 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(project / 'assets')),
        *arm_resources,
        include(gazebo, 'gz_sim.launch.py', {
            'gz_args': ['-r -s -v2 "', world, '"'],
            'on_exit_shutdown': 'true',
        }.items()),
        include(gazebo, 'gz_sim.launch.py', {
            'gz_args': ['-g -v2 ', LaunchConfiguration('gui_args')],
        }.items(),
                condition=IfCondition(LaunchConfiguration('gui'))),
        include(turtlebot, 'robot_state_publisher.launch.py', {'use_sim_time': 'true'}.items()),
        include(turtlebot, 'spawn_turtlebot3.launch.py'),
        Node(
            package='ros_gz_image',
            executable='image_bridge',
            arguments=['/crib_camera/image_raw'],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(project / 'launch' / 'arm.launch.py')),
            condition=IfCondition(LaunchConfiguration('arm')),
        ),
        GroupAction(
            condition=IfCondition(LaunchConfiguration('demo')),
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(PathJoinSubstitution([
                        FindPackageShare('breathing_monitor'), 'launch', 'breathing_launch.py',
                    ])),
                    launch_arguments={'show_graph': 'false'}.items(),
                ),
                Node(package='breathing_monitor', executable='face_detection', output='screen'),
                Node(package='breathing_monitor', executable='bassinet_decision', output='screen'),
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(project / 'rviz' / 'project.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
