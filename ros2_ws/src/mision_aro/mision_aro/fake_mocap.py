"""OptiTrack de mentira para la simulación.

Publica la pose de cada dron como lo va a hacer el framework del laboratorio (consigna 5.2):
un PoseStamped por dron (`pose_topic`, por defecto /mocap/{name}/pose), sacado de la TF que
publica el simulador. Además publica /poses (NamedPoseArray, el formato del nodo de mocap del
lab) por compatibilidad. La VENTANA y el OBJETIVO los publica el nodo `escenario`.

Para probar la parada de emergencia por pose perdida: `ros2 param set /fake_mocap
drop_pose cf2` deja de publicar la pose de cf2 (vacío = publica todas).

En el lab /poses llega a 120 Hz. Acá sale como mucho a la frecuencia del simulador (100 Hz con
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
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from mision_aro import comun


class FakeMocap(Node):

    def __init__(self):
        super().__init__('fake_mocap')
        comun.declarar(self, ['drones', 'world_frame', 'pose_topic'])
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('drop_pose', '')
        self.declare_parameter('noise_std', 0.0)
        self.declare_parameter('latency', 0.0)
        self.declare_parameter('drop_prob', 0.0)
        self.declare_parameter('outage_period', 0.0)
        self.declare_parameter('outage_duration', 0.0)
        self.declare_parameter('seed', 0)
        semilla = self.get_parameter('seed').value
        self.rng = random.Random(semilla if semilla else None)
        self.cola = deque()        # (instante de salida, publicador, mensaje)
        self.corte = None          # (dron, hasta) del corte en curso
        self.proximo_corte = None

        self.ultima = {}  # nombre del dron -> última Transform
        # Se lee /tf directo (sin tf2 Buffer): alcanza porque el simulador publica world -> cfX.
        self.create_subscription(TFMessage, 'tf', self._tf, 50)
        self.pub_poses = self.create_publisher(NamedPoseArray, 'poses', comun.QOS_POSES)
        self.pub_dron = {d: self.create_publisher(PoseStamped, comun.topico(self, 'pose_topic', d),
                                                  comun.QOS_POSES)
                         for d in comun.p(self, 'drones')}
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publicar)

    def _tf(self, msg):
        mundo = comun.p(self, 'world_frame')
        for t in msg.transforms:
            if t.header.frame_id == mundo:
                self.ultima[t.child_frame_id] = t.transform

    def publicar(self):
        stamp = self.get_clock().now().to_msg()
        mundo = comun.p(self, 'world_frame')
        arreglo = NamedPoseArray()
        arreglo.header.stamp, arreglo.header.frame_id = stamp, mundo
        sin_pose = self.get_parameter('drop_pose').value

        ahora = self.get_clock().now().nanoseconds * 1e-9
        ruido = self.get_parameter('noise_std').value
        perdida = self.get_parameter('drop_prob').value
        retraso = self.get_parameter('latency').value
        cortado = self._corte(ahora)

        for nombre, pub in self.pub_dron.items():
            t = self.ultima.get(nombre)
            if t is None or nombre == sin_pose or nombre == cortado:
                continue
            if perdida > 0 and self.rng.random() < perdida:
                continue
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = stamp, mundo
            msg.pose.position.x = t.translation.x + self.rng.gauss(0, ruido) if ruido else t.translation.x
            msg.pose.position.y = t.translation.y + self.rng.gauss(0, ruido) if ruido else t.translation.y
            msg.pose.position.z = t.translation.z + self.rng.gauss(0, ruido) if ruido else t.translation.z
            msg.pose.orientation = t.rotation
            self.cola.append((ahora + retraso, pub, msg))
            arreglo.poses.append(NamedPose(name=nombre, pose=msg.pose))

        while self.cola and self.cola[0][0] <= ahora:
            _, pub, msg = self.cola.popleft()
            pub.publish(msg)
        self.pub_poses.publish(arreglo)

    def _corte(self, ahora):
        """Dron que en este momento el OptiTrack "no ve" (o None)."""
        periodo = self.get_parameter('outage_period').value
        if periodo <= 0:
            return None
        if self.proximo_corte is None:
            self.proximo_corte = ahora + self.rng.uniform(0.5, 1.5) * periodo
        if self.corte is not None and ahora >= self.corte[1]:
            self.corte = None
        if self.corte is None and ahora >= self.proximo_corte:
            dron = self.rng.choice(list(self.pub_dron))
            dur = self.get_parameter('outage_duration').value
            self.corte = (dron, ahora + dur)
            self.proximo_corte = ahora + self.rng.uniform(0.5, 1.5) * periodo
            self.get_logger().info(f'OptiTrack: {dron} deja de verse {dur:.2f} s')
        return self.corte[0] if self.corte else None


def main():
    rclpy.init()
    nodo = FakeMocap()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Al cerrar con Ctrl+C, rclpy a veces falla tomando un mensaje que llegó justo
        # durante el apagado. Si no se está apagando, el error es real.
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
