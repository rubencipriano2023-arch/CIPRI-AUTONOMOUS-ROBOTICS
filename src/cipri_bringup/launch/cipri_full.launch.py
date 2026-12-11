"""CIPRI Autonomous Robotics - arranque completo do sistema.

Gazebo + robô + bridge  ->  SLAM (slam_toolbox)  ->  navegação (A* + PID + desvio + visão)  ->  RViz

Exemplos:
    # Navegação com objetivos dados no RViz ("2D Goal Pose")
    ros2 launch cipri_bringup cipri_full.launch.py

    # Mapeamento autónomo por exploração reativa
    ros2 launch cipri_bringup cipri_full.launch.py explore:=true

    # Missão autónoma por waypoints (percurso em S)
    ros2 launch cipri_bringup cipri_full.launch.py mission:=true

    # Sem interface do Gazebo (mais leve)
    ros2 launch cipri_bringup cipri_full.launch.py headless:=true

    # Modo leve para VMs / computadores com 8 GB de RAM (recomendado: com headless)
    ros2 launch cipri_bringup cipri_full.launch.py lite:=true headless:=true

    # Exploração autónoma por fronteiras (mapeia o mundo sozinho)
    ros2 launch cipri_bringup cipri_full.launch.py frontier:=true

    # Localização num mapa gravado com ./scripts/save_map.sh <nome>
    ros2 launch cipri_bringup cipri_full.launch.py slam_mode:=localization map:=$PWD/maps/<nome>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _validate_args(context, *args, **kwargs):
    """Valida os argumentos logo no arranque (antes de abrir o Gazebo)."""
    mode = LaunchConfiguration('slam_mode').perform(context).strip().lower()
    if mode not in ('mapping', 'localization'):
        raise RuntimeError(f"slam_mode inválido: '{mode}'. Use 'mapping' ou 'localization'.")
    if mode == 'localization':
        raw = LaunchConfiguration('map').perform(context).strip()
        if not raw:
            raise RuntimeError(
                'slam_mode:=localization precisa de map:=<caminho do mapa gravado, sem extensão>. '
                'Grave primeiro um mapa com ./scripts/save_map.sh <nome>.')
        path = os.path.abspath(os.path.expanduser(raw))
        base, ext = os.path.splitext(path)
        if ext in ('.posegraph', '.data', '.yaml', '.pgm'):
            path = base
        if not os.path.isfile(path + '.posegraph'):
            raise RuntimeError(
                f'Não encontrei {path}.posegraph. Grave o mapa com ./scripts/save_map.sh <nome> '
                'e indique map:=<pasta>/maps/<nome>.')
    return []


def generate_launch_description():
    pkg_bringup = get_package_share_directory('cipri_bringup')
    pkg_gazebo = get_package_share_directory('cipri_gazebo')
    pkg_desc = get_package_share_directory('cipri_description')

    world = LaunchConfiguration('world')
    lite = LaunchConfiguration('lite')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_slam = LaunchConfiguration('use_slam')
    use_vision = LaunchConfiguration('use_vision')
    explore = LaunchConfiguration('explore')
    mission = LaunchConfiguration('mission')
    frontier = LaunchConfiguration('frontier')
    slam_mode = LaunchConfiguration('slam_mode')
    map_file = LaunchConfiguration('map')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world, 'lite': lite, 'headless': headless, 'use_sim_time': 'true',
            'x': x, 'y': y, 'yaw': yaw,
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'slam.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'lite': lite,
                          'slam_mode': slam_mode, 'map': map_file}.items(),
        condition=IfCondition(use_slam),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'use_vision': use_vision,
            'explore': explore,
            'mission': mission,
            'frontier': frontier,
            'lite': lite,
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_desc, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='',
                              description='Mundo .sdf (vazio = normal ou leve conforme lite)'),
        DeclareLaunchArgument('lite', default_value='false',
                              description='Modo leve: sensores, física, SLAM e nós mais leves'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_slam', default_value='true'),
        DeclareLaunchArgument('use_vision', default_value='true'),
        DeclareLaunchArgument('explore', default_value='false'),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('frontier', default_value='false',
                              description='Exploração autónoma por fronteiras (frontier_explorer)'),
        DeclareLaunchArgument('slam_mode', default_value='mapping',
                              description="'mapping' ou 'localization'"),
        DeclareLaunchArgument('map', default_value='',
                              description='Mapa gravado (sem extensão) para slam_mode:=localization'),
        DeclareLaunchArgument('x', default_value='-4.5'),
        DeclareLaunchArgument('y', default_value='-4.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        OpaqueFunction(function=_validate_args),
        sim,
        # Dá tempo ao Gazebo para arrancar e publicar /clock e /tf
        TimerAction(period=4.0, actions=[slam]),
        TimerAction(period=6.0, actions=[navigation, rviz]),
    ])
