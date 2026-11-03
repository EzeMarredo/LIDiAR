"""
Reloj de simulación acelerado: publica /clock más rápido que el reloj real.

Todos los nodos de la simulación lógica (navegación, laberinto falso, misión,
brazo falso, juez) miden el tiempo con el reloj de ROS. Con use_sim_time:=true
ese reloj deja de ser el de la PC y pasa a ser /clock, que publica este nodo:
cada tick de pared avanza 'scale' veces más el reloj simulado. Con scale 10,
una prueba de 15 minutos del robot real dura 1.5 minutos.

A diferencia de subir las velocidades (FAST=1 en sim_batch.sh), no cambia nada
de la dinámica: el robot sigue yendo a 0.15 m/s, gira en 1.3 s y espera lo
mismo antes de decidir, solo que en tiempo simulado. Los segundos que anota el
juez son entonces segundos de robot real.

Límite: cada nodo tiene que alcanzar a procesar sus temporizadores. Si la PC no
llega (por ejemplo navigation a 20 Hz simulados = 200 Hz reales con scale 10),
los mensajes llegan "tarde" en tiempo simulado. Con 2 núcleos, scale 10 anda.

Este nodo NO usa use_sim_time: su temporizador es de pared.
"""

import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class SimClock(Node):

    def __init__(self):
        super().__init__('sim_clock')
        dyn = ParameterDescriptor(dynamic_typing=True)     # acepta 10 y 10.0
        self.scale = float(self.declare_parameter('scale', 10.0, dyn).value)
        rate = float(self.declare_parameter('rate_hz', 400.0, dyn).value)
        self.pub = self.create_publisher(Clock, '/clock', 10)
        self.sim_ns = 0
        self.last = time.monotonic()
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'reloj simulado x{self.scale:g} ({rate:.0f} Hz de pared)')

    def tick(self):
        now = time.monotonic()
        # el paso se limita: si la PC se trabó, el reloj simulado no salta de golpe
        dt = min(now - self.last, 0.02)
        self.last = now
        self.sim_ns += int(dt * self.scale * 1e9)
        msg = Clock()
        msg.clock.sec, msg.clock.nanosec = divmod(self.sim_ns, 1_000_000_000)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimClock()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
