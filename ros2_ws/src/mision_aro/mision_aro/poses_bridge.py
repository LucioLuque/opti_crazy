"""Traduce las poses del OptiTrack del formato del laboratorio al que usa la misión.

El nodo de mocap del lab (motion_capture_tracking) publica todas las poses juntas en /poses
(NamedPoseArray). La misión, como pide la consigna, lee un PoseStamped por dron
(`pose_topic`). Este nodo separa /poses en un tópico por dron.

    poses_array    tópico de entrada (por defecto /poses)
    frame_id       si no está vacío, reemplaza el frame del mensaje (en el lab viene 'mocap')
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from mision_aro import comun


class PosesBridge(Node):

    def __init__(self):
        super().__init__('poses_bridge')
        comun.declarar(self, ['drones', 'pose_topic', 'world_frame'])
        self.declare_parameter('poses_array', '/poses')
        self.declare_parameter('frame_id', '')
        self.pub = {d: self.create_publisher(PoseStamped, comun.topico(self, 'pose_topic', d),
                                             comun.QOS_POSES)
                    for d in comun.p(self, 'drones')}
        self.vistos = set()
        self.create_subscription(NamedPoseArray, self.get_parameter('poses_array').value,
                                 self._poses, comun.QOS_POSES)

    def _poses(self, msg):
        frame = self.get_parameter('frame_id').value or msg.header.frame_id
        for p in msg.poses:
            if p.name not in self.pub:
                continue
            out = PoseStamped()
            out.header.stamp, out.header.frame_id = msg.header.stamp, frame
            out.pose = p.pose
            self.pub[p.name].publish(out)
            if p.name not in self.vistos:
                self.vistos.add(p.name)
                self.get_logger().info(f'{p.name}: llega por {self.get_parameter("poses_array").value}'
                                       f' -> {comun.topico(self, "pose_topic", p.name)}')


def main():
    rclpy.init()
    nodo = PosesBridge()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
