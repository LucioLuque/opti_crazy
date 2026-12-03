"""Simulación completa: servidor simulado de crazyswarm2, mocap falso, misión, seguridad y RViz.

    ros2 launch mision_aro sim.launch.py                          # 3 drones, seguidor full_state
    ros2 launch mision_aro sim.launch.py drones:=cf1              # nivel 1
    ros2 launch mision_aro sim.launch.py drones:=cf1,cf2          # nivel 2
    ros2 launch mision_aro sim.launch.py follower_mode:=go_to     # seguidor de respaldo
    ros2 launch mision_aro sim.launch.py autostart:=true          # arranca sola
    ros2 launch mision_aro sim.launch.py levels:=auto autostart:=true   # niveles 1, 2 y 3 seguidos
    ros2 launch mision_aro sim.launch.py escenario:=random        # VENTANA y OBJETIVO al azar
    ros2 launch mision_aro sim.launch.py escenario:=random mover_ventana:=15   # y se mueve en vuelo
    ros2 launch mision_aro sim.launch.py realismo:=lab            # ruido, radio que se corta, etc.

Con escenario:=manual (por defecto) la VENTANA y el OBJETIVO se arrastran en RViz.
    ros2 launch mision_aro sim.launch.py backend:=np rviz:=false  # con física (lento)
    ros2 launch mision_aro sim.launch.py backend:=np controller:=pid

La misión arranca con: ros2 service call /mision/start std_srvs/srv/Trigger

En el simulador solo existen los drones de `drones` (los demás quedan deshabilitados), así no
hay drones quietos en el camino. El servidor se lanza acá y no con el launch.py de crazyswarm2
para poder usar config/server_sim.yaml y el backend 'rapido' (sim_server.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Imperfecciones de la realidad para probar robustez. 'lab' es lo que esperamos del
# laboratorio según el bag del 2026-11-18; 'duro', bastante peor. Ver fake_mocap.py, radio.py y
# sim_server.py.
REALISMO = {
    'lab': {
        'mocap': {'noise_std': 0.001, 'latency': 0.01, 'drop_prob': 0.01,
                  'outage_period': 30.0, 'outage_duration': 0.1},
        'radio': {'latency': 0.015, 'jitter': 0.03, 'drop_prob': 0.02,
                  'outage_period': 20.0, 'outage_duration': 0.3},
        'sim': {'lag': 0.15, 'disturbance': 0.01, 'watchdog': True},
    },
    'duro': {
        'mocap': {'noise_std': 0.003, 'latency': 0.02, 'drop_prob': 0.05,
                  'outage_period': 20.0, 'outage_duration': 0.15},
        'radio': {'latency': 0.05, 'jitter': 0.1, 'drop_prob': 0.1,
                  'outage_period': 10.0, 'outage_duration': 0.7},
        'sim': {'lag': 0.3, 'disturbance': 0.03, 'watchdog': True},
    },
}


def nodos(context):
    share = get_package_share_directory('mision_aro')
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    drones = [d.strip() for d in arg('drones').split(',') if d.strip()]

    with open(arg('crazyflies_yaml')) as f:
        crazyflies = yaml.safe_load(f)
    for nombre, robot in crazyflies['robots'].items():
        robot['enabled'] = nombre in drones
    faltan = set(drones) - set(crazyflies['robots'])
    if faltan:
        raise RuntimeError(f'drones que no están en {arg("crazyflies_yaml")}: {sorted(faltan)}')

    with open(arg('server_yaml')) as f:
        server = yaml.safe_load(f)['/crazyflie_server']['ros__parameters']
    realismo = REALISMO.get(arg('realismo'))
    if arg('realismo') not in ('', 'ninguno') and realismo is None:
        raise RuntimeError(f'realismo desconocido: {arg("realismo")} (ninguno | lab | duro)')
    server['sim']['backend'] = arg('backend')
    if realismo:
        server['sim'].update(realismo['sim'])
        server['sim']['seed'] = int(arg('seed'))
    server['sim']['controller'] = arg('controller')
    if arg('sim_mass'):
        server['sim']['mass'] = float(arg('sim_mass'))  # masa del modelo físico 'np' [kg]
    if server['sim']['backend'] == 'np':
        server['sim']['max_dt'] = 0.0  # que corra lo más rápido que pueda
    urdf = os.path.join(get_package_share_directory('crazyflie_description'),
                        'urdf', 'crazyflie_description.urdf')
    with open(urdf) as f:
        server['robot_description'] = f.read()

    comunes = [arg('params'), {'use_sim_time': True, 'drones': drones}]
    # Con radio imperfecta, la misión y la seguridad le hablan al nodo radio, que reenvía.
    via_radio = {'srv_prefix': '/radio/{name}',
                 'cmd_full_state_topic': '/radio/{name}/cmd_full_state'} if realismo else {}
    # levels: '' = una sola misión con todos; 'auto' = cf1, después cf1+cf2, después todos;
    # o explícito, separado por ';' (ej. 'cf1;cf1,cf2;cf1,cf2,cf3').
    if arg('levels') == 'auto':
        niveles = [','.join(drones[:k]) for k in range(1, len(drones) + 1)]
    else:
        niveles = [n for n in arg('levels').split(';') if n.strip()]
    mision = {'follower_mode': arg('follower_mode'),
              'autostart': arg('autostart').lower() == 'true',
              'z_bias': float(arg('z_bias')),
              'levels': niveles or [''],
              'level_pause': float(arg('level_pause')),
              'wait_start_between_levels': arg('wait_start_between_levels').lower() == 'true'}
    return [
        Node(package='mision_aro', executable='sim_server', name='crazyflie_server',
             output='screen', emulate_tty=True, parameters=[crazyflies, server]),
        Node(package='mision_aro', executable='fake_mocap', name='fake_mocap',
             parameters=comunes + [dict(realismo['mocap'] if realismo else {},
                                        seed=int(arg('seed')))], output='screen'),
        Node(package='mision_aro', executable='escenario', name='escenario',
             parameters=comunes + [{'mode': arg('escenario'), 'seed': int(arg('seed')),
                                    'random_move_period': float(arg('mover_ventana'))}],
             output='screen'),
        Node(package='mision_aro', executable='mission_manager', name='mission_manager',
             parameters=comunes + [mision, via_radio], output='screen', emulate_tty=True),
        Node(package='mision_aro', executable='safety', name='safety',
             parameters=comunes + [via_radio], output='screen', emulate_tty=True),
        Node(package='mision_aro', executable='viz', name='viz',
             parameters=comunes, output='screen'),
    ] + ([Node(package='mision_aro', executable='radio', name='radio', output='screen',
               parameters=comunes + [dict(realismo['radio'], seed=int(arg('seed')))])]
         if realismo else []) + [
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'config', 'mision.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = get_package_share_directory('mision_aro')
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='cf1,cf2,cf3'),
        DeclareLaunchArgument('follower_mode', default_value='full_state'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('z_bias', default_value='0.0'),  # corrección de altura [m]
        DeclareLaunchArgument('levels', default_value=''),
        # Escenario: manual (VENTANA y OBJETIVO se arrastran en RViz) o random (sorteados).
        DeclareLaunchArgument('escenario', default_value='manual'),
        DeclareLaunchArgument('seed', default_value='0'),
        # Imperfecciones de la realidad: ninguno | lab | duro
        DeclareLaunchArgument('realismo', default_value='ninguno'),
        # Solo random: cada cuántos segundos se corre la VENTANA en vuelo (0 = nunca).
        DeclareLaunchArgument('mover_ventana', default_value='0.0'),
        DeclareLaunchArgument('level_pause', default_value='5.0'),
        DeclareLaunchArgument('wait_start_between_levels', default_value='false'),
        DeclareLaunchArgument('crazyflies_yaml',
                              default_value=os.path.join(share, 'config', 'crazyflies_sim.yaml')),
        DeclareLaunchArgument('server_yaml',
                              default_value=os.path.join(share, 'config', 'server_sim.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'sim.yaml')),
        DeclareLaunchArgument('backend', default_value='rapido'),
        # Controlador del firmware simulado: mellinger | pid (con backend 'rapido' no importa).
        DeclareLaunchArgument('controller', default_value='mellinger'),
        # Masa del modelo físico (backend np) [kg]; vacío = la de crazyswarm2 (0.034).
        DeclareLaunchArgument('sim_mass', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodos),
    ])
