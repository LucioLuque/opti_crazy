from types import SimpleNamespace

from geometry_msgs.msg import Pose, PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray

import numpy as np

from hoop_mission.planner import Hoop
from hoop_mission.shared import MocapInput, geofence_from_pads, hoop_topic_variants


def test_hoop_topic_with_both_names():
    assert hoop_topic_variants('/vrpn_mocap/ventana1/pose') == [
        '/vrpn_mocap/ventana1/pose', '/vrpn_mocap/Ventana1/pose']
    assert hoop_topic_variants('/vrpn_mocap/Ventana1/pose') == [
        '/vrpn_mocap/Ventana1/pose', '/vrpn_mocap/ventana1/pose']


def test_other_topics_unchanged():
    assert hoop_topic_variants('/virtual_scene/hoop') == ['/virtual_scene/hoop']
    assert hoop_topic_variants('/ventana/pose') == ['/ventana/pose']


class FakeNode:
    """Lo mínimo de un Node para MocapInput: parámetros, suscripciones y logger."""

    def __init__(self, **params):
        self.params = params
        self.subs = {}  # tópico -> callback

    def has_parameter(self, name):
        return name in self.params

    def declare_parameter(self, name, value):
        self.params.setdefault(name, value)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_subscription(self, _type, topic, callback, _qos):
        self.subs[topic] = callback

    def get_logger(self):
        return SimpleNamespace(warn=lambda _msg: None)


def poses_array(**positions):
    msg = NamedPoseArray()
    for name, x in positions.items():
        pose = Pose()
        pose.position.x = float(x)
        msg.poses.append(NamedPose(name=name, pose=pose))
    return msg


def test_falls_back_to_poses_without_direct_topic():
    node = FakeNode()
    drones, hoops = [], []
    MocapInput(node, ['cf1'], on_drone=lambda d, m: drones.append((d, m.pose.position.x)),
               on_hoop=lambda m, src: hoops.append((src, m.pose.position.x)))
    # Sin /vrpn_mocap: se toma de /poses, la VENTANA con cualquier mayúscula.
    node.subs['/poses'](poses_array(cf1=1, Ventana1=2, cf9=3))
    assert drones == [('cf1', 1.0)]
    assert hoops == [('/poses (Ventana1)', 2.0)]


def test_no_fallback_when_direct_topic_arrives():
    node = FakeNode()
    drones = []
    MocapInput(node, ['cf1'], on_drone=lambda d, m: drones.append(m.pose.position.x))
    direct = PoseStamped()
    direct.pose.position.x = 5.0
    node.subs['/vrpn_mocap/cf1/pose'](direct)
    node.subs['/poses'](poses_array(cf1=1))
    assert drones == [5.0]


def test_virtual_hoop_not_taken_from_poses():
    node = FakeNode(hoop_topic='/virtual_scene/hoop')
    hoops = []
    MocapInput(node, [], on_hoop=lambda m, src: hoops.append(src))
    node.subs['/poses'](poses_array(Ventana1=2))
    assert hoops == []


def test_geofence_from_pads():
    # Ventana en x = -0,68 con la normal en x; pads entre x = 0,95 y 1,12 (como el 07/12).
    hoop = Hoop(center=np.array([-0.68, -0.37, 1.14]), normal=np.array([1.0, 0.0, 0.0]),
                radius=0.23)
    pads = [np.array([0.98, -1.46, 0.07]), np.array([0.95, -0.45, 0.07]),
            np.array([1.12, 0.54, 0.07])]
    low, high = geofence_from_pads(pads, hoop, 0.3, [4.0, 4.0, 2.0],
                                   [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0])
    assert np.allclose(high, [1.42, 2.0, 2.0]) and np.allclose(low, [-2.58, -2.0, 0.0])


def test_geofence_with_pads_on_the_other_side():
    hoop = Hoop(center=np.array([0.0, 0.5, 1.0]), normal=np.array([0.0, -1.0, 0.0]), radius=0.23)
    pads = [np.array([0.0, -1.2, 0.07]), np.array([0.5, -1.0, 0.07])]
    low, high = geofence_from_pads(pads, hoop, 0.3, [4.0, 4.0, 2.0],
                                   [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0])
    assert np.allclose(low, [-2.0, -1.5, 0.0]) and np.allclose(high, [2.0, 2.5, 2.0])
