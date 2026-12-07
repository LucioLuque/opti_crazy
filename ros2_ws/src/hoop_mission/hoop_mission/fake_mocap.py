"""OptiTrack de mentira para la simulación.

Publica la pose de cada dron igual que el OptiTrack del laboratorio (consigna 5.2): un
PoseStamped por dron en `pose_topic` (/vrpn_mocap/{name}/pose, el mismo nombre que en el lab),
sacado de la TF que publica el simulador. La VENTANA y el OBJETIVO los publica el nodo
`virtual_scene`.

Para probar la parada de emergencia por pose perdida: `ros2 param set /fake_mocap
drop_pose cf2` deja de publicar la pose de cf2 (vacío = publica todas).

En el lab las poses llegan a 120 Hz. Acá sale como mucho a la frecuencia del simulador (100 Hz con
dt = 0.01), porque el timer corre con el reloj simulado.

Imperfecciones del OptiTrack real, para probar robustez (todas en 0 por defecto):
  noise_std        ruido gaussiano en la posición [m]
  latency          retraso de cada pose [s]
  drop_prob        probabilidad de perder un cuadro
  outage_period    cada cuánto un dron al azar deja de verse [s] (0 = nunca)
  outage_duration  cuánto dura ese corte [s] (más de 0,2 s dispara la parada de emergencia)
"""
import random
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from hoop_mission import shared


class FakeMocap(Node):

    def __init__(self):
        super().__init__('fake_mocap')
        shared.declare_mission_parameters(self, ['drones', 'world_frame', 'pose_topic'])
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('drop_pose', '')
        self.declare_parameter('noise_std', 0.0)
        self.declare_parameter('latency', 0.0)
        self.declare_parameter('drop_prob', 0.0)
        self.declare_parameter('outage_period', 0.0)
        self.declare_parameter('outage_duration', 0.0)
        self.declare_parameter('seed', 0)
        seed = self.get_parameter('seed').value
        self.rng = random.Random(seed if seed else None)
        self.queue = deque()       # (instante de salida, publicador, mensaje): para el retraso
        self.outage = None         # (dron, hasta) del corte en curso
        self.next_outage = None    # cuándo empieza el próximo corte

        self.last_transform = {}   # nombre del dron -> última Transform del simulador
        # Se lee /tf directo (sin tf2 Buffer): alcanza porque el simulador publica world -> cfX.
        self.create_subscription(TFMessage, 'tf', self._on_tf, 50)
        self.pub_pose = {d: self.create_publisher(PoseStamped,
                                                  shared.topic(self, 'pose_topic', d),
                                                  shared.QOS_POSES)
                         for d in shared.param_value(self, 'drones')}
        self.create_timer(1.0 / self.get_parameter('rate').value, self._publish)

    def _on_tf(self, msg):
        world = shared.param_value(self, 'world_frame')
        for t in msg.transforms:
            if t.header.frame_id == world:
                self.last_transform[t.child_frame_id] = t.transform

    def _publish(self):
        """Encola la pose de cada dron (con ruido y pérdidas) y publica las que ya cumplieron el
        retraso."""
        now = self.get_clock().now().nanoseconds * 1e-9
        hidden = (self.get_parameter('drop_pose').value, self._outage_drone(now))
        drop_prob = self.get_parameter('drop_prob').value
        latency = self.get_parameter('latency').value
        for name, pub in self.pub_pose.items():
            t = self.last_transform.get(name)
            if t is None or name in hidden:
                continue
            if drop_prob > 0 and self.rng.random() < drop_prob:
                continue
            self.queue.append((now + latency, pub, self._pose_msg(t)))
        while self.queue and self.queue[0][0] <= now:
            _, pub, msg = self.queue.popleft()
            pub.publish(msg)

    def _pose_msg(self, transform):
        """PoseStamped con la pose del simulador, más ruido gaussiano si `noise_std` > 0."""
        noise = self.get_parameter('noise_std').value
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = shared.param_value(self, 'world_frame')
        p = transform.translation
        msg.pose.position.x = p.x + self.rng.gauss(0, noise) if noise else p.x
        msg.pose.position.y = p.y + self.rng.gauss(0, noise) if noise else p.y
        msg.pose.position.z = p.z + self.rng.gauss(0, noise) if noise else p.z
        msg.pose.orientation = transform.rotation
        return msg

    def _outage_drone(self, now):
        """Dron que en este momento el OptiTrack "no ve" (o None)."""
        period = self.get_parameter('outage_period').value
        if period <= 0:
            return None
        if self.next_outage is None:
            self.next_outage = now + self.rng.uniform(0.5, 1.5) * period
        if self.outage is not None and now >= self.outage[1]:
            self.outage = None
        if self.outage is None and now >= self.next_outage:
            drone = self.rng.choice(list(self.pub_pose))
            duration = self.get_parameter('outage_duration').value
            self.outage = (drone, now + duration)
            self.next_outage = now + self.rng.uniform(0.5, 1.5) * period
            self.get_logger().info(f'OptiTrack: {drone} deja de verse {duration:.2f} s')
        return self.outage[0] if self.outage else None


def main():
    rclpy.init()
    node = FakeMocap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Al cerrar con Ctrl+C, rclpy a veces falla tomando un mensaje que llegó justo
        # durante el apagado. Si no se está apagando, el error es real.
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
