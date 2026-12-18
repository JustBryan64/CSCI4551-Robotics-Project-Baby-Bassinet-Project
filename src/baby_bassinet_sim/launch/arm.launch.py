
"""Spawn the OpenMANIPULATOR-X into an already-running Gazebo world.

This launch file does not start Gazebo. The project launch file is
responsible for starting the simulation.

Tune placement:
    arm_x:=1.32 arm_y:=0 arm_z:=1.16 arm_yaw:=0

Tune safety limits:
    arm_effort:=475 gripper_effort:=95
"""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NAMESPACE = 'arm'


def scale_urdf(urdf, s):
    """Scale robot dimensions, mass, and inertia."""
    root = ET.fromstring(urdf)

    def mul(elem, attr, k):
        if attr in elem.attrib:
            elem.set(
                attr,
                ' '.join(repr(float(v) * k) for v in elem.get(attr).split())
            )

    for origin in root.iter('origin'):
        mul(origin, 'xyz', s)

    for mesh in root.iter('mesh'):
        if 'scale' in mesh.attrib:
            mul(mesh, 'scale', s)
        else:
            mesh.set('scale', f'{s} {s} {s}')

    for tag, attrs in (
        ('box', ['size']),
        ('cylinder', ['radius', 'length']),
        ('sphere', ['radius']),
    ):
        for geom in root.iter(tag):
            for attr in attrs:
                mul(geom, attr, s)

    for mass in root.iter('mass'):
        mul(mass, 'value', s ** 3)

    for inertia in root.iter('inertia'):
        for attr in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'):
            mul(inertia, attr, s ** 5)

    for joint in root.iter('joint'):
        limit = joint.find('limit')
        if joint.get('type') == 'prismatic' and limit is not None:
            for attr in ('lower', 'upper', 'velocity'):
                mul(limit, attr, s)

    return ET.tostring(root, encoding='unicode')


def launch_setup(context):

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    # Locate the OpenMANIPULATOR description package.
    description = Path(
        get_package_share_directory('open_manipulator_description')
    )

    xacro_file = (
        description
        / 'urdf'
        / 'open_manipulator_x'
        / 'open_manipulator_x.urdf.xacro'
    )

    # Generate the robot description for Gazebo simulation.
    robot_desc = xacro.process_file(
        str(xacro_file),
        mappings={'use_sim': 'true'}
    ).toprettyxml(indent='  ')

    # Preserve the upstream world link and world_fixed joint so the arm base
    # stays fixed while its articulated joints remain available to ros2_control.

    # Reduce the joint effort limits to the configured safety values.
    def lower_limit(match):
        tag = match.group(0)

        effort = (
            arg('gripper_effort')
            if 'lower="-0.011"' in tag
            else arg('arm_effort')
        )

        return tag.replace('effort="1000"', f'effort="{effort}"')

    robot_desc, patched = re.subn(
        r'<limit [^>]*effort="1000"[^>]*/>',
        lower_limit,
        robot_desc
    )

    if patched != 6:
        raise RuntimeError(
            f'Expected 6 joint limits to patch, found {patched}'
        )

    # Place the Gazebo control plugin in the arm namespace.
    if '</parameters>' not in robot_desc:
        raise RuntimeError(
            'gz_ros2_control plugin block not found in the arm description'
        )

    robot_desc = robot_desc.replace(
        '</parameters>',
        f'</parameters><ros><namespace>/{NAMESPACE}</namespace></ros>',
        1
    )

    # Apply the configured robot size.
    scale = float(arg('arm_scale'))

    if scale != 1.0:
        robot_desc = scale_urdf(robot_desc, scale)

    # Publish the robot description and joint transforms.
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=NAMESPACE,
        output='screen',
        parameters=[
            {
                'robot_description': robot_desc,
                'use_sim_time': True,
            }
        ],
    )

    # Spawn the robot into the Gazebo world started by project.launch.py.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-string', robot_desc,
            '-name', 'open_manipulator_x',
            '-allow_renaming', 'true',
            '-x', arg('arm_x'),
            '-y', arg('arm_y'),
            '-z', arg('arm_z'),
            '-Y', arg('arm_yaw'),
        ],
    )

    # Create controller spawners using the arm controller manager.
    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[
                controller,
                '--controller-manager',
                f'/{NAMESPACE}/controller_manager',
                '--controller-manager-timeout',
                '60',
                '--switch-timeout',
                '30',
            ],
        )

    joint_states = spawner('joint_state_broadcaster')

    return [
        state_publisher,
        spawn,

        # Start the joint state broadcaster after spawning the robot.
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=[joint_states],
            )
        ),

        # Start the arm and gripper controllers after the broadcaster.
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_states,
                on_exit=[
                    spawner('arm_controller'),
                    spawner('gripper_controller'),
                ],
            )
        ),
    ]


def generate_launch_description():

    return LaunchDescription([

        # Add the OpenMANIPULATOR resources to Gazebo's search path.
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            str(
                Path(
                    get_package_share_directory(
                        'open_manipulator_description'
                    )
                ).parent
            )
        ),

        # Robot placement arguments.
        DeclareLaunchArgument('arm_x', default_value='1.32'),
        DeclareLaunchArgument('arm_y', default_value='0'),
        DeclareLaunchArgument('arm_z', default_value='1.16'),
        DeclareLaunchArgument('arm_yaw', default_value='0'),

        # Safety limits.
        DeclareLaunchArgument(
            'arm_effort',
            default_value='475',
            description='Maximum effort for the four arm joints',
        ),

        DeclareLaunchArgument(
            'gripper_effort',
            default_value='95',
            description='Maximum gripper finger force',
        ),

        # Robot size multiplier.
        DeclareLaunchArgument(
            'arm_scale',
            default_value='4',
            description='Uniform size multiplier for the arm',
        ),

        OpaqueFunction(function=launch_setup),
    ])
