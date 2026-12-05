"""Vuelo real: solo los nodos propios, contra el framework del laboratorio.

No levanta simulador ni mocap falso: las poses y los servicios de los drones los da el lab.
Los nombres de tópicos y servicios están en config/lab.yaml (o el que se pase con params:=).

    ros2 launch mision_aro lab.launch.py drones:=cf1                       # nivel 1
    ros2 launch mision_aro lab.launch.py drones:=cf1,cf2,cf3 levels:=auto  # los 3 niveles
    ros2 launch mision_aro lab.launch.py params:=/ruta/a/mi_lab.yaml

Opciones para el laboratorio tal como está hoy:
    poses_array:=/poses      el mocap del lab publica todo junto en /poses (NamedPoseArray):
                             se levanta poses_bridge para separarlo en un PoseStamped por dron
    ventana_virtual:=true    no hay ventana ni objetivo reales: los publica el nodo escenario
                             (se arrastran en RViz con la herramienta Interact, tecla i)
    objetivo_virtual:=true   la VENTANA es la real (OptiTrack) y solo el OBJETIVO es virtual:
                             arranca en `goal` y se arrastra en RViz

Antes de arrancar, revisar que todo esté conectado:
    ros2 run mision_aro chequeo --ros-args --params-file <params>
La misión arranca con: ros2 service call /mision/start std_srvs/srv/Trigger
(autostart queda apagado por defecto: en el lab conviene arrancar a mano.)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodos(context):
    share = get_package_share_directory('mision_aro')
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    drones = [d.strip() for d in arg('drones').split(',') if d.strip()]
    if arg('levels') == 'auto':
        niveles = [','.join(drones[:k]) for k in range(1, len(drones) + 1)]
    else:
        niveles = [n for n in arg('levels').split(';') if n.strip()]

    virtual = arg('ventana_virtual').lower() == 'true'
    solo_objetivo = not virtual and arg('objetivo_virtual').lower() == 'true'
    comunes = [arg('params'), {'drones': drones}]
    if virtual:
        # La ventana virtual va por su propio tópico, para no mezclarse con la del OptiTrack.
        comunes.append({'goal_topic': '/escenario/objetivo', 'hoop_topic': '/escenario/ventana'})
    elif solo_objetivo:
        comunes.append({'goal_topic': '/escenario/objetivo'})
    mision = {'follower_mode': arg('follower_mode'),
              'autostart': arg('autostart').lower() == 'true',
              'z_bias': float(arg('z_bias')),
              'levels': niveles or [''],
              'level_pause': float(arg('level_pause')),
              'wait_start_between_levels': arg('wait_start_between_levels').lower() == 'true'}
    extras = []
    if arg('poses_array'):
        extras.append(Node(package='mision_aro', executable='poses_bridge', name='poses_bridge',
                           parameters=comunes + [{'poses_array': arg('poses_array'),
                                                  'frame_id': arg('frame_id')}],
                           output='screen'))
    if virtual or solo_objetivo:
        extras.append(Node(package='mision_aro', executable='escenario', name='escenario',
                           parameters=comunes + [{'mode': 'manual',
                                                  'solo_objetivo': solo_objetivo}],
                           output='screen'))
    return extras + [
        Node(package='mision_aro', executable='mission_manager', name='mission_manager',
             parameters=comunes + [mision], output='screen', emulate_tty=True),
        Node(package='mision_aro', executable='safety', name='safety',
             parameters=comunes, output='screen', emulate_tty=True),
        Node(package='mision_aro', executable='viz', name='viz',
             parameters=comunes, output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'config', 'mision.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = get_package_share_directory('mision_aro')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'lab.yaml')),
        DeclareLaunchArgument('drones', default_value='cf1'),
        DeclareLaunchArgument('follower_mode', default_value='full_state'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('z_bias', default_value='0.0'),
        DeclareLaunchArgument('levels', default_value=''),
        DeclareLaunchArgument('level_pause', default_value='10.0'),
        DeclareLaunchArgument('wait_start_between_levels', default_value='true'),
        DeclareLaunchArgument('poses_array', default_value=''),
        DeclareLaunchArgument('frame_id', default_value='world'),
        DeclareLaunchArgument('ventana_virtual', default_value='false'),
        DeclareLaunchArgument('objetivo_virtual', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodos),
    ])
