"""Arranca o Gazebo Harmonic com o mundo CIPRI, faz spawn do robô e liga a bridge ROS 2 <-> Gazebo.

Uso:
    ros2 launch cipri_gazebo sim.launch.py
    ros2 launch cipri_gazebo sim.launch.py headless:=true x:=-4.5 y:=-4.5
    ros2 launch cipri_gazebo sim.launch.py lite:=true      # modo leve (VM / 8 GB de RAM)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('cipri_gazebo')
    pkg_desc = get_package_share_directory('cipri_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'cipri_world.sdf')
    lite_world = os.path.join(pkg_gazebo, 'worlds', 'cipri_world_lite.sdf')
    bridge_config = os.path.join(pkg_gazebo, 'config', 'ros_gz_bridge.yaml')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'cipri_robot.urdf.xacro')

    world_arg = LaunchConfiguration('world')
    lite = LaunchConfiguration('lite')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    # '-r' arranca a simulação de imediato; '-s' corre apenas o servidor (sem GUI)
    gz_flags = PythonExpression([
        "'-r -s -v 3 ' if '", headless, "'.lower() == 'true' else '-r -v 3 '"
    ])

    # Mundo: o indicado em world:=..., senão o normal ou o leve conforme lite:=...
    world = PythonExpression([
        "'", world_arg, "' if '", world_arg, "' else ('", lite_world, "' if '", lite,
        "'.lower() == 'true' else '", default_world, "')"
    ])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' lite:=', lite]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [gz_flags, world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'cipri',
            '-topic', 'robot_description',
            '-x', x, '-y', y, '-z', '0.02',
            '-Y', yaw,
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='',
                              description='Caminho para o ficheiro .sdf (vazio = escolha automática)'),
        DeclareLaunchArgument('lite', default_value='false',
                              description='true = modo leve (sensores e física mais leves)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo sem interface gráfica'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x', default_value='-4.5'),
        DeclareLaunchArgument('y', default_value='-4.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_gazebo, 'worlds')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_desc)),

        gz_sim,
        robot_state_publisher,
        spawn_robot,
        bridge,
    ])
