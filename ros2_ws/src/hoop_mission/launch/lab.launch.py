"""Vuelo real.

No levanta simulador ni mocap falso: usa las poses y los servicios de los drones reales.
Los nombres de tópicos y servicios están en config/lab.yaml; también se puede pasar otro
archivo con params:=.

    ros2 launch hoop_mission lab.launch.py drones:=cf1                       # nivel 1
    ros2 launch hoop_mission lab.launch.py drones:=cf1,cf2,cf3 levels:=auto  # los 3 niveles
    ros2 launch hoop_mission lab.launch.py params:=/ruta/a/mi_lab.yaml

Opciones para el laboratorio. Lo virtual lo publica el nodo virtual_scene y se arrastra en RViz
(tecla i):
    virtual_hoop:=true   VENTANA virtual en /virtual_scene/hoop, en vez de la del OptiTrack;
                         arranca donde dice la sección `virtual_scene` de lab.yaml.
    virtual_goal:=true   OBJETIVO virtual en /virtual_scene/goal, en vez de quedar fijo en `goal`;
                         arranca en `goal` de lab.yaml.
    offset_correction:=false   sin la corrección del corrimiento de cada dron (lab.yaml la
                         activa; ver offset.py).

Antes de arrancar, con la misión ya lanzada, revisar que todo esté conectado con:
    ros2 run hoop_mission preflight
La misión arranca con: ros2 service call /mission/start std_srvs/srv/Trigger (con levels, los
niveles siguientes arrancan solos; con wait_start_between_levels:=true, cada uno espera su start)
"""
import os
from datetime import datetime

import launch.logging
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def parse_levels(levels_arg, drones):
    """Niveles: 'auto' (cf1, después cf2,cf3, después todos) o a mano, separados por ';'
    (ej. 'cf1;cf2,cf3'). Vacío = una sola misión con todos.

    En 'auto', el nivel k vuela con los k drones que menos volaron hasta ahí (a igualdad, en el
    orden de `drones`), así se reparte la batería: con 3 drones el nivel 2 es cf2,cf3 y no cf1,cf2."""
    if levels_arg == 'auto':
        flights = {d: 0 for d in drones}
        levels = []
        for k in range(1, len(drones) + 1):
            chosen = sorted(drones, key=lambda d: (flights[d], drones.index(d)))[:k]
            chosen.sort(key=drones.index)
            for d in chosen:
                flights[d] += 1
            levels.append(','.join(chosen))
        return levels
    return [level for level in levels_arg.split(';') if level.strip()]


def nodes(context):
    share = get_package_share_directory('hoop_mission')  # ruta del paquete instalado
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731 valor de un argumento

    drones = [d.strip() for d in arg('drones').split(',') if d.strip()]  # ["cf1", "cf2", "cf3"]
    # Log de la misión y de la seguridad también en archivos: <log_dir>/<fecha_hora>/
    # (mission_manager-*-stdout.log, safety-*-stdout.log). Vacío = solo en pantalla.
    output = 'screen'
    if arg('log_dir'):
        folder = os.path.join(os.path.abspath(arg('log_dir')),
                              datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
        os.makedirs(folder, exist_ok=True)
        launch.logging.launch_config.log_dir = folder
        output = 'full'  # pantalla + launch.log + un archivo por nodo en folder
        print(f'Log de la misión y la seguridad en {folder}')
    virtual_hoop = arg('virtual_hoop').lower() == 'true'
    virtual_goal = arg('virtual_goal').lower() == 'true'

    common = [arg('params'), {'drones': drones}]
    # Formación que gira en cada viaje [°] (0 = no gira). Vacío: lo que diga el yaml.
    if arg('formation_spin_deg'):
        common.append({'formation_spin_deg': float(arg('formation_spin_deg'))})
    # Corrección del corrimiento de cada dron con la pose (true/false). Vacío: lo que diga el yaml.
    if arg('offset_correction'):
        common.append({'offset_correction': arg('offset_correction').lower() == 'true'})
    # Si son virtuales, pisan los tópicos por defecto (los reales).
    if virtual_hoop:
        common.append({'hoop_topic': '/virtual_scene/hoop'})
    if virtual_goal:
        common.append({'goal_topic': '/virtual_scene/goal'})

    # follower_mode: full_state o go_to.
    # autostart: true o false (espera /mission/start para arrancar).
    mission = {'follower_mode': arg('follower_mode'),
               'autostart': arg('autostart').lower() == 'true',
               'levels': parse_levels(arg('levels'), drones) or [''],
               'level_pause': float(arg('level_pause')),
               'wait_start_between_levels': arg('wait_start_between_levels').lower() == 'true'}
    launched = []
    if virtual_hoop or virtual_goal:
        launched.append(Node(package='hoop_mission', executable='virtual_scene', name='virtual_scene',
                             parameters=common + [{'mode': 'manual',
                                                   'publish_hoop': virtual_hoop,
                                                   'publish_goal': virtual_goal,
                                                   'goal_from_param': True,
                                                   'goal_behind_hoop': 0.0 if virtual_hoop
                                                   else float(arg('goal_behind_hoop'))}],
                             output='screen'))
    return launched + [
        Node(package='hoop_mission', executable='mission_manager', name='mission_manager',
             parameters=common + [mission], output=output, emulate_tty=True),
        Node(package='hoop_mission', executable='safety', name='safety',
             parameters=common, output=output, emulate_tty=True),
        Node(package='hoop_mission', executable='viz', name='viz',
             parameters=common, output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'config', 'mission.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = get_package_share_directory('hoop_mission')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'lab.yaml')),
        DeclareLaunchArgument('drones', default_value='cf1'),
        DeclareLaunchArgument('follower_mode', default_value='full_state'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('levels', default_value=''),
        DeclareLaunchArgument('level_pause', default_value='2.0'),
        # false: un solo /mission/start; los niveles siguientes arrancan solos después de la pausa.
        DeclareLaunchArgument('wait_start_between_levels', default_value='false'),
        DeclareLaunchArgument('formation_spin_deg', default_value=''),
        DeclareLaunchArgument('offset_correction', default_value=''),
        DeclareLaunchArgument('virtual_hoop', default_value='false'),
        DeclareLaunchArgument('virtual_goal', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # Con la VENTANA real y el OBJETIVO virtual: dónde arranca el OBJETIVO [m detrás de ella].
        DeclareLaunchArgument('goal_behind_hoop', default_value='0.8'),
        DeclareLaunchArgument('log_dir', default_value='logs_lab'),
        OpaqueFunction(function=nodes),
    ])
