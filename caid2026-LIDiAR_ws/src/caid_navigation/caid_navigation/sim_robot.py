#!/usr/bin/env python3
"""
Robot simulado con física (reemplaza a la ESP32 para probar navigation_node).

Hace lo mismo que el firmware: lee /cmd_vel (lazo abierto) y /motion/cmd (control
de movimiento de la ESP, esp_motion = motion.c) y publica /ultrasonic, /imu y
/motion/state, con los defectos del robot real (ver maze_physics). En RViz muestra
dónde está el robot DE VERDAD (flecha roja), para compararlo con lo que cree
navigation_node (el modelo, TF map -> base_footprint). Si se separan, la navegación
se perdió.
Sin cámara: sirve para probar el movimiento y el mapa (explora todo y termina en
EXPLORED_ALL; después RETURN vuelve al inicio).

Uso: ros2 launch caid_bringup sim_fisico.launch.xml   (maze:=8x8 para el de 3.2 x 3.2 m)
y después, para que explore:
  ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand \
    "{mode: 1, target_color: red, reset_map: true}"
"""

import math

from caid_navigation.esp_motion import EspMotion
from caid_navigation.maze_physics import imu_msg, Maze, MAZES, Robot
from geometry_msgs.msg import Point, Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import ColorRGBA, Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray

DT = 0.005


class SimRobot(Node):

    def __init__(self):
        super().__init__('sim_robot')
        cell = float(self.declare_parameter('cell_length', 0.40).value)
        seed = int(self.declare_parameter('seed', 0).value)
        name = str(self.declare_parameter('maze', 'default').value)
        if name not in MAZES:
            self.get_logger().error(f'Laberinto "{name}" desconocido: uso "default" '
                                    f'(hay: {", ".join(MAZES)})')
            name = 'default'
        self.maze = Maze(MAZES[name], cell=cell)
        self.robot = Robot(
            self.maze, seed=seed,
            speed_gain=float(self.declare_parameter('speed_gain', 0.85).value),
            turn_gain=float(self.declare_parameter('turn_gain', 0.70).value),
            drift=float(self.declare_parameter('drift', 0.10).value),
            imu_bias_dps=float(self.declare_parameter('imu_bias_dps', 0.3).value),
            imu=bool(self.declare_parameter('imu', True).value),
            crosstalk=float(self.declare_parameter('crosstalk', 0.0).value))
        self.esp = EspMotion()

        self.us_pub = self.create_publisher(Float32MultiArray, '/ultrasonic', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.motion_pub = self.create_publisher(Float32MultiArray, '/motion/state', 10)
        self.create_subscription(Float32MultiArray, '/motion/cmd', self._on_motion, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim_robot/markers', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_timer(0.02, self._tick)             # 4 pasos de física por tick
        self.create_timer(0.2, self._markers)
        self.get_logger().info(f'Robot simulado en el laberinto {name} (celda {cell} m)')

    def _on_cmd(self, msg):
        self.esp.set_twist(msg.linear.x, msg.angular.z, self.robot.t)

    def _on_motion(self, msg):
        self.esp.command(list(msg.data), self.robot.t)

    def _tick(self):
        r = self.robot
        for _ in range(4):
            r.run_esp(self.esp)                         # watchdog incluido, como el firmware
            r.step(DT)
            us, imu = r.poll()
            if us is not None:
                self.us_pub.publish(Float32MultiArray(data=[float(d) for d in us]))
            if imu is not None:
                self.imu_pub.publish(imu_msg(*imu))
                self.motion_pub.publish(Float32MultiArray(data=[float(x) for x in self.esp.state]))
        if r.collided:
            self.get_logger().warn('¡Choque!', throttle_duration_sec=2.0)
            r.collided = False

    def _marker(self, ns, mid, mtype, x, y, sx, sy, sz, rgba, yaw=0.0, z=0.05):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position = Point(x=x, y=y, z=z)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        return m

    def _markers(self):
        ma = MarkerArray()
        r = self.robot
        ma.markers.append(self._marker('real', 0, Marker.ARROW, r.x, r.y, 0.20, 0.06, 0.06,
                                       (0.9, 0.1, 0.1, 0.9), yaw=r.yaw, z=0.12))
        for i, ((x1, y1), (x2, y2)) in enumerate(self.maze.walls):
            ma.markers.append(self._marker(
                'sim_walls', i, Marker.CUBE, (x1 + x2) / 2, (y1 + y2) / 2,
                max(abs(x2 - x1), 0.01), max(abs(y2 - y1), 0.01), 0.15,
                (0.3, 0.3, 0.35, 0.5), z=0.075))
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = SimRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
