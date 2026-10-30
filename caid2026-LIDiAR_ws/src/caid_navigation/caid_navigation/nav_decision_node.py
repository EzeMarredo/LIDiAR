"""
Nodo de decisión de navegación: mapa topológico + exploración + flechas.

Servicio
    /navigation/decide   caid_interfaces/srv/DecideJunction
        Lo llama la capa reactiva (navigation_node) al llegar al centro de una
        intersección, curva o callejón. Responde qué dirección tomar.

Entradas
    /perception/arrows     ArrowDetectionArray   flechas confirmadas
    /odom                  nav_msgs/Odometry     para el rumbo al ver una flecha
    /mission/target_color  std_msgs/String       "red" | "green" | "blue" ("" = ninguno)
    /navigation/go_home    std_msgs/Empty        cambiar a "volver al inicio"
    /navigation/go_node    std_msgs/Int32        ir a un nodo conocido (-1 = cancelar)

Salidas
    /navigation/map        visualization_msgs/MarkerArray  el grafo, para RViz
    /navigation/decision   std_msgs/String                 cada decisión y su motivo
"""

import math

from caid_interfaces.msg import ArrowDetection, ArrowDetectionArray
from caid_interfaces.srv import DecideJunction
from caid_navigation.explorer import Explorer
from caid_navigation.topo_map import TopoMap
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Int32, String
from visualization_msgs.msg import Marker, MarkerArray

# Los mensajes usan el nombre del color (contrato del equipo); el explorador, un id.
COLOR_IDS = {'red': 0, 'green': 1, 'blue': 2}
ARROW_COLOR_RGB = {0: (1.0, 0.1, 0.1), 1: (0.1, 0.8, 0.1), 2: (0.1, 0.3, 1.0)}


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavDecisionNode(Node):

    def __init__(self):
        super().__init__('nav_decision_node')
        seg = float(self.declare_parameter('segment_length', 0.30).value)
        gate_frac = float(self.declare_parameter('assoc_gate_fraction', 0.65).value)
        self.min_conf = float(self.declare_parameter('min_arrow_confidence', 0.5).value)
        self.ignore_after = float(
            self.declare_parameter('arrow_ignore_after_junction_s', 1.0).value)
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value

        self.ex = Explorer(tmap=TopoMap(assoc_gate=gate_frac * seg), min_arrow_conf=self.min_conf)
        self.yaw = 0.0
        self.started = False
        self.last_decision_t = None

        self.create_service(DecideJunction, '/navigation/decide', self.on_decide)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self.on_arrows, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/mission/target_color', self.on_target, 10)
        self.create_subscription(Empty, '/navigation/go_home', lambda _m: self.ex.go_home(), 10)
        self.create_subscription(Int32, '/navigation/go_node', self.on_go_node, 10)
        self.pub_map = self.create_publisher(MarkerArray, '/navigation/map', 1)
        self.pub_dec = self.create_publisher(String, '/navigation/decision', 10)

    # ------------------------------------------------------------ entradas
    def on_odom(self, msg: Odometry):
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        if not self.started:
            self.ex.start(self.yaw)        # el primer odom define el nodo de inicio
            self.started = True

    def on_target(self, msg: String):
        self.ex.goal_color = COLOR_IDS.get(msg.data.strip().lower())

    def on_go_node(self, msg: Int32):
        self.ex.go_to(None if msg.data < 0 else int(msg.data))

    def on_arrows(self, msg: ArrowDetectionArray):
        # Justo después de decidir, la flecha de ESA intersección puede seguir en
        # cuadro mientras el robot gira: no hay que asignarla a la próxima.
        if self.last_decision_t is not None:
            dt = (self.get_clock().now() - self.last_decision_t).nanoseconds * 1e-9
            if dt < self.ignore_after:
                return
        for a in msg.arrows:
            color_id = COLOR_IDS.get(a.color.strip().lower())
            if a.direction == ArrowDetection.UNKNOWN or color_id is None:
                continue
            self.ex.on_arrow(color_id, a.direction, a.segments, a.confidence, self.yaw)

    # ------------------------------------------------------------ servicio
    def on_decide(self, req, res):
        if not self.started:
            self.ex.start(req.yaw)
            self.started = True
        d = self.ex.on_junction(req.yaw, req.open_forward, req.open_left, req.open_right,
                                req.dist_from_last)
        res.action = d.action
        res.expected_segments = d.expected_segments
        res.reason = d.reason
        self.last_decision_t = self.get_clock().now()
        self.pub_dec.publish(String(data=f'nodo {d.node_id}: accion {d.action} ({d.reason})'))
        self.get_logger().info(f'nodo {d.node_id}: {d.reason} -> {d.action}')
        self.publish_map()
        return res

    # ------------------------------------------------------------ RViz
    def publish_map(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        nodes = Marker()
        nodes.header.frame_id, nodes.header.stamp = self.odom_frame, stamp
        nodes.ns, nodes.id, nodes.type = 'nodes', 0, Marker.SPHERE_LIST
        nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.05
        nodes.color.r, nodes.color.g, nodes.color.b, nodes.color.a = 1.0, 0.8, 0.0, 1.0
        nodes.pose.orientation.w = 1.0
        edges = Marker()
        edges.header = nodes.header
        edges.ns, edges.id, edges.type = 'edges', 1, Marker.LINE_LIST
        edges.scale.x = 0.01
        edges.color.r = edges.color.g = edges.color.b = 0.8
        edges.color.a = 1.0
        edges.pose.orientation.w = 1.0
        for n in self.ex.tmap.nodes.values():
            nodes.points.append(Point(x=n.x, y=n.y, z=0.0))
        for e in self.ex.tmap.edges.values():
            a, b = self.ex.tmap.nodes[e.a], self.ex.tmap.nodes[e.b]
            edges.points += [Point(x=a.x, y=a.y, z=0.0), Point(x=b.x, y=b.y, z=0.0)]
        arr.markers += [nodes, edges]
        k = 10
        for n in self.ex.tmap.nodes.values():
            for color, hint in n.hints.items():
                m = Marker()
                m.header = nodes.header
                m.ns, m.id, m.type = 'hints', k, Marker.ARROW
                k += 1
                ang = hint.absdir * math.pi / 2
                tip = Point(x=n.x + 0.12 * math.cos(ang), y=n.y + 0.12 * math.sin(ang), z=0.02)
                m.points = [Point(x=n.x, y=n.y, z=0.02), tip]
                m.scale.x, m.scale.y, m.scale.z = 0.015, 0.03, 0.03
                r, g, b = ARROW_COLOR_RGB.get(color, (1.0, 1.0, 1.0))
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
                arr.markers.append(m)
        self.pub_map.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = NavDecisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
