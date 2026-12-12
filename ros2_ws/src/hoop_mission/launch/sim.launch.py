"""Simulación completa: servidor simulado de crazyswarm2, mocap falso, misión, seguridad y RViz.

    ros2 launch hoop_mission sim.launch.py                          # 3 drones, seguidor full_state
    ros2 launch hoop_mission sim.launch.py drones:=cf1              # nivel 1
    ros2 launch hoop_mission sim.launch.py drones:=cf1,cf2          # nivel 2
    ros2 launch hoop_mission sim.launch.py follower_mode:=go_to     # seguidor de respaldo
    ros2 launch hoop_mission sim.launch.py autostart:=true          # arranca sola
    ros2 launch hoop_mission sim.launch.py levels:=auto autostart:=true   # niveles 1, 2 y 3 seguidos
    ros2 launch hoop_mission sim.launch.py scene:=random            # VENTANA y OBJETIVO al azar
    ros2 launch hoop_mission sim.launch.py scene:=random move_hoop:=15   # y se mueve en vuelo
    ros2 launch hoop_mission sim.launch.py realism:=lab             # ruido, radio que se corta, etc.

Con scene:=manual (por defecto) la VENTANA y el OBJETIVO se arrastran en RViz.
    ros2 launch hoop_mission sim.launch.py backend:=np rviz:=false  # con física (lento)

El controlador (Mellinger) y la masa (0,038 kg, la de los drones del lab) son fijos: están en
config/server_sim.yaml.

La misión arranca con: ros2 service call /mission/start std_srvs/srv/Trigger

En el simulador solo existen los drones de `drones` (los demás quedan deshabilitados), así no
hay drones quietos en el camino. El servidor se lanza acá y no con el launch.py de crazyswarm2
para poder usar config/server_sim.yaml y el backend 'fast' (sim_server.py).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Imperfecciones de la realidad para probar robustez. 'lab' es lo que esperamos del
# laboratorio según los bags; 'hard', bastante peor. 'lab' se comparó el 08/12 con los bags del
# 04/12 y del 07/12: tiene que dar igual o peor que el lab en todo (atraso, temblor, sesgo,
# error en movimiento, cortes del OptiTrack). Ver fake_mocap.py, radio.py y
# sim_server.py.
REALISM = {
    'lab': {
        'mocap': {'noise_std': 0.001, 'latency': 0.01, 'drop_prob': 0.01,
                  'outage_period': 30.0, 'outage_duration': 0.1},
        'radio': {'latency': 0.015, 'jitter': 0.03, 'drop_prob': 0.02,
                  'outage_period': 20.0, 'outage_duration': 0.3},
        'sim': {'lag': 0.12, 'disturbance': 0.016, 'sag': 0.025, 'drift': 0.07, 'drift_tau': 10.0,
                'watchdog': True},
    },
    'hard': {
        'mocap': {'noise_std': 0.003, 'latency': 0.02, 'drop_prob': 0.05,
                  'outage_period': 20.0, 'outage_duration': 0.15},
        'radio': {'latency': 0.05, 'jitter': 0.1, 'drop_prob': 0.1,
                  'outage_period': 10.0, 'outage_duration': 0.7},
        'sim': {'lag': 0.3, 'disturbance': 0.03, 'sag': 0.03, 'drift': 0.09, 'drift_tau': 12.0,
                'watchdog': True},
    },
}

# Dominio de ROS del laboratorio: ahí están los drones reales.
LAB_DOMAIN = '66'


def check_not_on_lab_network():
    """La simulación usa los mismos tópicos y servicios que el lab (/vrpn_mocap/..., /cfX/takeoff):
    si corriera en la red del lab, sus poses y comandos se mezclarían con los de los drones
    reales."""
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    if domain == LAB_DOMAIN or profile:
        raise RuntimeError(
            f'La simulación no se lanza conectada al lab (ROS_DOMAIN_ID={domain}'
            + (f', FASTRTPS_DEFAULT_PROFILES_FILE={profile}' if profile else '') + '). '
            'En esta terminal: unset FASTRTPS_DEFAULT_PROFILES_FILE; '
            'export ROS_DOMAIN_ID=31 ROS_LOCALHOST_ONLY=1')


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
    check_not_on_lab_network()  # para no estar en la misma red del lab

    share = get_package_share_directory('hoop_mission')  # ruta del paquete instalado
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731 valor de un argumento

    drones = [d.strip() for d in arg('drones').split(',') if d.strip()]  # ["cf1", "cf2", "cf3"]

    # Drones del simulador: solo existen los de `drones`.
    with open(arg('crazyflies_yaml')) as f:
        crazyflies = yaml.safe_load(f)
    for name, robot in crazyflies['robots'].items():
        robot['enabled'] = name in drones
    # Yaw de los drones apoyados [°]: un valor para todos o uno por dron (en el orden de
    # `drones`), p. ej. 180 o 180,0,90. Vacío = lo del yaml (0 si no dice nada).
    if arg('initial_yaw'):
        yaws = [float(v) for v in arg('initial_yaw').split(',')]
        if len(yaws) == 1:
            yaws *= len(drones)
        if len(yaws) != len(drones):
            raise RuntimeError(f'initial_yaw: {len(yaws)} valores para {len(drones)} drones')
        for name, yaw in zip(drones, yaws):
            crazyflies['robots'][name]['initial_yaw_deg'] = yaw
    missing = set(drones) - set(crazyflies['robots'])
    if missing:
        raise RuntimeError(f'drones que no están en {arg("crazyflies_yaml")}: {sorted(missing)}')

    # Servidor simulado: backend, realismo y modelo 3D.
    with open(arg('server_yaml')) as f:
        server = yaml.safe_load(f)['/crazyflie_server']['ros__parameters']
    realism = REALISM.get(arg('realism'))
    if arg('realism') not in ('', 'none') and realism is None:
        raise RuntimeError(f'realism desconocido: {arg("realism")} (none | lab | hard)')
    server['sim']['backend'] = arg('backend')
    if realism:
        server['sim'].update(realism['sim'])
        server['sim']['seed'] = int(arg('seed'))
    if server['sim']['backend'] == 'np':
        server['sim']['max_dt'] = 0.0  # que corra lo más rápido que pueda
    urdf = os.path.join(get_package_share_directory('crazyflie_description'),
                        'urdf', 'crazyflie_description.urdf')
    with open(urdf) as f:
        server['robot_description'] = f.read()

    common = [arg('params'), {'use_sim_time': True, 'drones': drones}]
    # Formación que gira en cada viaje [°] (0 = no gira). Vacío: lo que diga el yaml.
    if arg('formation_spin_deg'):
        common.append({'formation_spin_deg': float(arg('formation_spin_deg'))})
    # Corrección del corrimiento de cada dron con la pose (true/false). Vacío: lo que diga el yaml.
    if arg('offset_correction'):
        common.append({'offset_correction': arg('offset_correction').lower() == 'true'})
    # Con radio imperfecta, la misión y la seguridad le hablan al nodo radio, que reenvía.
    via_radio = {'srv_prefix': '/radio/{name}',
                 'cmd_full_state_topic': '/radio/{name}/cmd_full_state'} if realism else {}

    # follower_mode: full_state o go_to.
    # autostart: true o false (espera /mission/start para arrancar).
    mission = {'follower_mode': arg('follower_mode'),
               'autostart': arg('autostart').lower() == 'true',
               'levels': parse_levels(arg('levels'), drones) or [''],
               'level_pause': float(arg('level_pause')),
               'wait_start_between_levels': arg('wait_start_between_levels').lower() == 'true'}
    launched = [
        Node(package='hoop_mission', executable='sim_server', name='crazyflie_server',
             output='screen', emulate_tty=True, parameters=[crazyflies, server]),
        Node(package='hoop_mission', executable='fake_mocap', name='fake_mocap',
             parameters=common + [dict(realism['mocap'] if realism else {},
                                       seed=int(arg('seed')))], output='screen'),
        Node(package='hoop_mission', executable='virtual_scene', name='virtual_scene',
             parameters=common + [{'mode': arg('scene'), 'seed': int(arg('seed')),
                                   'random_move_period': float(arg('move_hoop'))}],
             output='screen'),
        Node(package='hoop_mission', executable='mission_manager', name='mission_manager',
             parameters=common + [mission, via_radio], output='screen', emulate_tty=True),
        Node(package='hoop_mission', executable='safety', name='safety',
             parameters=common + [via_radio], output='screen', emulate_tty=True),
        Node(package='hoop_mission', executable='viz', name='viz',
             parameters=common, output='screen'),
    ]
    if realism:
        launched.append(Node(package='hoop_mission', executable='radio', name='radio',
                             output='screen',
                             parameters=common + [dict(realism['radio'], seed=int(arg('seed')))]))
    launched.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                         arguments=['-d', os.path.join(share, 'config', 'mission.rviz')],
                         parameters=[{'use_sim_time': True}],
                         condition=IfCondition(LaunchConfiguration('rviz'))))
    return launched


def generate_launch_description():
    share = get_package_share_directory('hoop_mission')
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='cf1,cf2,cf3'),
        DeclareLaunchArgument('follower_mode', default_value='full_state'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('levels', default_value=''),
        # Escena virtual: manual (VENTANA y OBJETIVO se arrastran en RViz) o random.
        DeclareLaunchArgument('scene', default_value='manual'),
        DeclareLaunchArgument('seed', default_value='0'),
        # Imperfecciones de la realidad: none | lab | hard
        DeclareLaunchArgument('realism', default_value='none'),
        # Solo random: cada cuántos segundos se corre la VENTANA en vuelo (0 = nunca).
        DeclareLaunchArgument('move_hoop', default_value='0.0'),
        DeclareLaunchArgument('level_pause', default_value='2.0'),
        DeclareLaunchArgument('wait_start_between_levels', default_value='false'),
        DeclareLaunchArgument('formation_spin_deg', default_value=''),
        DeclareLaunchArgument('offset_correction', default_value=''),
        DeclareLaunchArgument('initial_yaw', default_value=''),
        DeclareLaunchArgument('crazyflies_yaml',
                              default_value=os.path.join(share, 'config', 'crazyflies_sim.yaml')),
        DeclareLaunchArgument('server_yaml',
                              default_value=os.path.join(share, 'config', 'server_sim.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'sim.yaml')),
        DeclareLaunchArgument('backend', default_value='fast'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
