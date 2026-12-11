"""Pilha de navegação autónoma CIPRI (C++ + Python).

    astar_planner (Py) ──/plan──► pid_controller (C++) ──/cmd_vel_nav──► obstacle_avoidance (C++) ──/cmd_vel──► robô
                                                                              ▲            ▲
    vision_node (Py, OpenCV) ──/vision/obstacle_detected────────────────────┘          /scan

Uso (com simulação + SLAM a correr):
    ros2 launch cipri_bringup navigation.launch.py
    ros2 launch cipri_bringup navigation.launch.py explore:=true      # exploração reativa
    ros2 launch cipri_bringup navigation.launch.py frontier:=true     # exploração por fronteiras
    ros2 launch cipri_bringup navigation.launch.py mission:=true
    ros2 launch cipri_bringup navigation.launch.py lite:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('cipri_bringup')
    lite_overlay = os.path.join(pkg_bringup, 'config', 'cipri_params_lite.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_vision = LaunchConfiguration('use_vision')
    explore = LaunchConfiguration('explore')
    mission = LaunchConfiguration('mission')
    frontier = LaunchConfiguration('frontier')
    lite = LaunchConfiguration('lite')

    # Em modo leve aplica-se por cima a sobreposição cipri_params_lite.yaml;
    # caso contrário volta a aplicar-se o próprio params_file (não muda nada).
    overlay = PythonExpression([
        "'", lite_overlay, "' if '", lite, "'.lower() == 'true' else '", params_file, "'"
    ])

    common = [params_file, overlay, {'use_sim_time': use_sim_time}]

    # A exploração reativa (C++) só fica ativa se pedida e se a de fronteiras não estiver ligada
    reactive_explore = PythonExpression([
        "'", explore, "'.lower() == 'true' and '", frontier, "'.lower() != 'true'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_bringup, 'config', 'cipri_params.yaml'),
            description='Parâmetros dos nós CIPRI'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_vision', default_value='true',
                              description='Arrancar o nó de visão OpenCV'),
        DeclareLaunchArgument('explore', default_value='false',
                              description='Exploração reativa quando não há objetivo (mapeamento autónomo)'),
        DeclareLaunchArgument('mission', default_value='false',
                              description='Executar a missão de waypoints automaticamente'),
        DeclareLaunchArgument('frontier', default_value='false',
                              description='Exploração autónoma por fronteiras (frontier_explorer)'),
        DeclareLaunchArgument('lite', default_value='false',
                              description='true = parâmetros leves (cipri_params_lite.yaml)'),

        # ---------------- C++ ----------------
        Node(
            package='cipri_control',
            executable='pid_controller_node',
            name='pid_controller',
            parameters=common,
            output='screen',
        ),
        Node(
            package='cipri_control',
            executable='obstacle_avoidance_node',
            name='obstacle_avoidance',
            parameters=common + [{'explore_when_idle': reactive_explore, 'use_vision': use_vision}],
            output='screen',
        ),

        # ---------------- Python ----------------
        Node(
            package='cipri_navigation',
            executable='astar_planner',
            name='astar_planner',
            parameters=common,
            output='screen',
        ),
        Node(
            package='cipri_navigation',
            executable='vision_node',
            name='vision_node',
            parameters=common,
            condition=IfCondition(use_vision),
            output='screen',
        ),
        Node(
            package='cipri_navigation',
            executable='frontier_explorer',
            name='frontier_explorer',
            parameters=common,
            condition=IfCondition(frontier),
            output='screen',
        ),
        Node(
            package='cipri_navigation',
            executable='mission_node',
            name='mission_node',
            parameters=common,
            condition=IfCondition(mission),
            output='screen',
        ),
    ])
