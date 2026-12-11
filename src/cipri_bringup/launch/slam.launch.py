"""SLAM 2D com slam_toolbox: mapeamento ou localização num mapa gravado.

Uso (com a simulação já a correr):
    # Mapeamento (por omissão)
    ros2 launch cipri_bringup slam.launch.py
    ros2 launch cipri_bringup slam.launch.py lite:=true

    # Localização num mapa gravado com ./scripts/save_map.sh <nome>
    ros2 launch cipri_bringup slam.launch.py slam_mode:=localization map:=~/cipri_autonomous_robotics/maps/<nome>
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _resolve_map_path(raw: str) -> str:
    """Aceita o caminho com ou sem extensão (.posegraph/.data/.yaml/.pgm) e devolve-o sem extensão."""
    path = os.path.abspath(os.path.expanduser(raw.strip()))
    base, ext = os.path.splitext(path)
    if ext in ('.posegraph', '.data', '.yaml', '.pgm'):
        path = base
    return path


def _setup(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory('cipri_bringup')
    pkg_slam = get_package_share_directory('slam_toolbox')
    config = os.path.join(pkg_bringup, 'config')

    mode = LaunchConfiguration('slam_mode').perform(context).strip().lower()
    lite = LaunchConfiguration('lite').perform(context).strip().lower() == 'true'
    params_arg = LaunchConfiguration('slam_params_file').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    if mode == 'localization':
        map_arg = LaunchConfiguration('map').perform(context)
        if not map_arg.strip():
            raise RuntimeError(
                'slam_mode:=localization precisa de map:=<caminho do mapa gravado, sem extensão>. '
                'Grave primeiro um mapa com ./scripts/save_map.sh <nome>.')
        map_path = _resolve_map_path(map_arg)
        if not os.path.isfile(map_path + '.posegraph'):
            raise RuntimeError(
                f'Não encontrei {map_path}.posegraph. O modo de localização usa o "pose graph" '
                'gravado pelo slam_toolbox (./scripts/save_map.sh grava-o automaticamente).')

        base_params = params_arg or os.path.join(config, 'slam_toolbox_localization_params.yaml')
        with open(base_params, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
        ros_params = data['slam_toolbox']['ros__parameters']
        ros_params['mode'] = 'localization'
        ros_params['map_file_name'] = map_path

        tmp = tempfile.NamedTemporaryFile(
            'w', prefix='cipri_slam_localization_', suffix='.yaml', delete=False, encoding='utf-8')
        yaml.safe_dump(data, tmp, sort_keys=False)
        tmp.close()

        launch_file = 'localization_launch.py'
        params_file = tmp.name
        info = f'SLAM em modo LOCALIZAÇÃO no mapa {map_path}'
    elif mode == 'mapping':
        default = 'slam_toolbox_params_lite.yaml' if lite else 'slam_toolbox_params.yaml'
        launch_file = 'online_async_launch.py'
        params_file = params_arg or os.path.join(config, default)
        info = f'SLAM em modo MAPEAMENTO ({os.path.basename(params_file)})'
    else:
        raise RuntimeError(f"slam_mode inválido: '{mode}'. Use 'mapping' ou 'localization'.")

    return [
        LogInfo(msg=info),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_slam, 'launch', launch_file)),
            launch_arguments={
                'slam_params_file': params_file,
                'use_sim_time': use_sim_time,
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('slam_mode', default_value='mapping',
                              description="'mapping' (construir mapa) ou 'localization' (usar mapa gravado)"),
        DeclareLaunchArgument('map', default_value='',
                              description='Mapa gravado para o modo localization (caminho sem extensão)'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='Ficheiro de parâmetros do slam_toolbox (vazio = automático)'),
        DeclareLaunchArgument('lite', default_value='false',
                              description='true = parâmetros leves no modo mapping'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
