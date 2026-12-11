"""
Nodo de misión: ejecuta la prueba completa (3 cubos) coordinando navegación y brazo.

Toda la lógica está en mission_logic.Mission (sin ROS, testeada con pytest). Este
nodo solo traduce: mensajes ROS -> eventos de la máquina de estados, y efectos de
la máquina -> mensajes / goals de acción.

Entradas
    /mission/start         std_msgs/Empty                 arranca la prueba
    /mission/stop          std_msgs/Empty                 frena todo (HOLD) y vuelve a IDLE
    /navigation/status     caid_interfaces/NavStatus      estado de navigation_node
    /perception/cube       caid_interfaces/CubeDetection  un mensaje por cubo visto
    /perception/arrows     caid_interfaces/ArrowDetectionArray  flechas confirmadas
    /perception/deposit    caid_interfaces/DepositDetection (opcional, deposit.use_detection)
    /mission/manual_done   std_msgs/Bool                  arm_mode manual: el operador terminó
                                                          con el brazo (true listo, false no pude)

Depósito (canastos en la zona de inicio): por color, un punto [x, y, z] en
base_link con el robot parado donde navegación lo deja al volver (AT_START).
Prioridad: detección del canasto (deposit.use_detection) > punto configurado
(deposit.points.<color>) > postura fija poses.place de manipulation_node. Si
el PLACE falla, la misión reintenta una vez con la postura fija.

Brazo durante el recorrido (arm_hold.*): mientras el robot anda (explorar,
acercarse, volver) el brazo queda en la posición inicial arm_hold.home (pinza abierta);
llevando un cubo, en arm_hold.carry (pinza cerrada: no se suelta). Se mueve de a un
servo por vez (base, hombro, codo, pinza) con /arm/state. Agarrando o dejando no se
toca (lo maneja manipulation_node o el operador). Sin misión, si la navegación anda
(órdenes sueltas desde el panel), también la posición inicial.

Salidas
    /navigation/command    caid_interfaces/NavCommand     órdenes a navigation_node
    /arm/command           std_msgs/Float32MultiArray     brazo durante el recorrido
    /pick_place            caid_interfaces/action/PickPlace (cliente) agarrar / soltar
    /mission/state         caid_interfaces/MissionState   estado (al cambiar y a 2 Hz)
"""

import math
from typing import Dict, List, Optional

from caid_interfaces.action import PickPlace
from caid_interfaces.msg import (ArrowDetectionArray, CubeDetection, DepositDetection,
                                 MissionState, NavCommand, NavStatus)
from caid_mission.mission_logic import (ACTIVE_NAV, APPROACH, DELIVER, DONE, Effect, ERROR,
                                        EXPLORE, IDLE, Mission, MissionParams, RETURN)
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, Float32MultiArray, String


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission_node')
        p = MissionParams()
        for name, val in vars(p).items():
            desc = ParameterDescriptor(dynamic_typing=True)
            v = self.declare_parameter(name, val, desc).value
            setattr(p, name, [str(c) for c in v] if isinstance(val, list) else type(val)(v))
        self.cube_min_conf = float(self.declare_parameter('cube_min_confidence', 0.5).value)
        self.arrow_min_conf = float(self.declare_parameter('arrow_min_confidence', 0.6).value)
        # flechas más lejos que esto no fijan ni cuentan color: la navegación solo sigue
        # las cercanas (arrows.max_dist) y con una azul a 2 m fijaba el azul mientras
        # las de enfrente eran roja y verde
        self.arrow_max_dist = float(self.declare_parameter('arrow_max_dist', 1.5).value)
        dyn = ParameterDescriptor(dynamic_typing=True)
        self.deposit_frame = str(self.declare_parameter('deposit.frame', 'base_link').value)
        self.deposit_points: Dict[str, List[float]] = {}
        for c in p.order:
            v = self.declare_parameter(f'deposit.points.{c}', [0.0], dyn).value
            if v is not None and len(v) == 3:
                self.deposit_points[c] = [float(x) for x in v]
        self.use_deposit = bool(self.declare_parameter('deposit.use_detection', False).value)
        self.deposit_fresh = float(self.declare_parameter('deposit.fresh', 1.0).value)
        autostart = bool(self.declare_parameter('autostart', False).value)
        delay = float(self.declare_parameter('autostart_delay', 3.0).value)
        rate = float(self.declare_parameter('rate_hz', 10.0).value)

        self.arm_hold = bool(self.declare_parameter('arm_hold.enabled', True).value)
        self.hold_home = [float(v) for v in self.declare_parameter(
            'arm_hold.home', [90.0, 80.0, 70.0, 150.0], dyn).value]
        self.hold_carry = [float(v) for v in self.declare_parameter(
            'arm_hold.carry', [90.0, 80.0, 70.0, 85.0], dyn).value]
        self._arm_state = None
        self._hold_sent = (None, 0.0)       # (comando, t)
        # el operador movió el brazo desde el panel (/arm/operator): no se lo lleva a la
        # postura del recorrido mientras siga este estado de la misión
        self._op_arm_state = None

        self.m = Mission(p)
        self.cubes: Dict[str, CubeDetection] = {}      # última detección válida por color
        self.deposits: Dict[str, DepositDetection] = {}
        self.goal_handle = None
        self._last_published = None
        self._log_len = 0

        self.pub_cmd = self.create_publisher(NavCommand, '/navigation/command', 10)
        self.pub_state = self.create_publisher(MissionState, '/mission/state', 10)
        # colores que faltan entregar: la navegación sigue flechas de esos colores cuando
        # no ve las del color buscado (no las de un cubo ya entregado)
        self.pub_pending = self.create_publisher(String, '/mission/pending', 10)
        self.create_subscription(NavStatus, '/navigation/status', self.on_status, 10)
        self.create_subscription(CubeDetection, '/perception/cube', self.on_cube, 20)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self.on_arrows, 10)
        self.create_subscription(DepositDetection, '/perception/deposit', self.on_deposit, 10)
        self.create_subscription(Empty, '/mission/start', lambda _m: self.start(), 10)
        self.create_subscription(Empty, '/mission/stop', self.on_stop, 10)
        self.create_subscription(Bool, '/mission/manual_done', self.on_manual, 10)
        self.pub_arm = self.create_publisher(Float32MultiArray, '/arm/command', 10)
        self.create_subscription(Empty, '/arm/operator', self._on_arm_operator, 10)
        self.create_subscription(Float32MultiArray, '/arm/state', self._on_arm_state,
                                 qos_profile_sensor_data)
        self.arm = ActionClient(self, PickPlace, 'pick_place')

        # arm_mode se puede cambiar en vivo (nav_monitor o ros2 param set), salvo con el
        # brazo trabajando (GRASP / DEPOSIT)
        self.add_on_set_parameters_callback(self._on_set_params)
        self.create_timer(1.0 / rate, self.on_tick)
        self.create_timer(0.5, self.publish_state)
        if autostart:
            self._autostart = self.create_timer(delay, self._do_autostart)
        self.get_logger().info(f'mission_node listo; estrategia {p.strategy}, '
                               f'cubos en el camino: {p.opportunistic}, orden {p.order}, '
                               f'brazo: {p.arm_mode}, '
                               f'depósitos configurados: {sorted(self.deposit_points)}. '
                               f'Arranca con: ros2 topic pub --once /mission/start '
                               f'std_msgs/msg/Empty "{{}}"')

    def _on_set_params(self, params):
        for p in params:
            if p.name != 'arm_mode':
                continue
            mode = str(p.value)
            if mode not in ('auto', 'manual'):
                return SetParametersResult(successful=False, reason='arm_mode: auto o manual')
            if mode != self.m.p.arm_mode and self.m.state in (3, 5):     # GRASP, DEPOSIT
                return SetParametersResult(
                    successful=False, reason='el brazo está trabajando: cambiar después')
        for p in params:
            if p.name == 'arrow_stale':
                self.m.p.arrow_stale = float(p.value)
                self.get_logger().info(f'rastro perdido tras {self.m.p.arrow_stale:.0f} s')
            if p.name == 'arm_mode' and str(p.value) != self.m.p.arm_mode:
                self.m.p.arm_mode = str(p.value)
                self.get_logger().info(f'brazo: {self.m.p.arm_mode}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------ tiempo
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ eventos
    def start(self):
        self.get_logger().info('START')
        self.apply(self.m.on_start(self.now()))

    def _do_autostart(self):
        self._autostart.cancel()
        self.start()

    def on_stop(self, _msg):
        self.get_logger().warn('STOP')
        self.apply(self.m.on_stop(self.now()))

    def on_manual(self, msg: Bool):
        if not self.m.waiting_operator():
            self.get_logger().warn('aviso del operador ignorado: la misión no espera el brazo '
                                   f'(arm_mode {self.m.p.arm_mode}, estado {self.m.state})')
            return
        self.get_logger().info(f'operador: {"listo" if msg.data else "no pude"}')
        self.apply(self.m.on_manual(bool(msg.data), self.now()))

    def on_status(self, msg: NavStatus):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 or self.now()
        self.apply(self.m.on_nav_status(int(msg.state), t, msg.target_color.strip().lower()))

    def on_cube(self, msg: CubeDetection):
        color = msg.color.strip().lower()
        if msg.found and msg.position_valid and color and msg.confidence >= self.cube_min_conf:
            self.cubes[color] = msg
            rng = math.hypot(msg.position.x, msg.position.y)
            self.apply(self.m.on_cube(color, self.now(), rng))

    def on_arrows(self, msg: ArrowDetectionArray):
        for a in msg.arrows:
            color = a.color.strip().lower()
            far = a.position_valid and math.hypot(a.position.x, a.position.y) > self.arrow_max_dist
            if color and a.confidence >= self.arrow_min_conf and not far:
                self.apply(self.m.on_arrow(color, self.now()))

    def on_deposit(self, msg: DepositDetection):
        color = msg.color.strip().lower()
        if msg.found and msg.position_valid and color:
            self.deposits[color] = msg

    def on_tick(self):
        self.apply(self.m.tick(self.now()))
        self._hold_arm()

    # ------------------------------------------------------------ brazo en el recorrido
    def _on_arm_state(self, msg):
        if len(msg.data) >= 4:
            self._arm_state = [float(x) for x in msg.data[:4]]

    def _on_arm_operator(self, _msg):
        if self._op_arm_state != self.m.state:
            self.get_logger().info('brazo: lo mueve el operador (no lo llevo a la postura '
                                   'del recorrido hasta el próximo estado)')
        self._op_arm_state = self.m.state

    def _hold_target(self):
        if not self.arm_hold:
            return None
        s = self.m.state
        if self._op_arm_state is not None:
            if s == self._op_arm_state:
                return None                        # el operador manda el brazo
            self._op_arm_state = None
        if s in (EXPLORE, APPROACH, RETURN):
            return self.hold_home
        if s == DELIVER:
            return self.hold_carry
        if s in (IDLE, DONE, ERROR) and self.m.nav_state in ACTIVE_NAV:
            return self.hold_home              # órdenes sueltas a la navegación
        return None                            # agarrando / dejando: no se toca

    def _hold_arm(self):
        """Lleva el brazo a la postura del recorrido, de a un servo (base..pinza)."""
        target = self._hold_target()
        if target is None:
            return
        now = self.now()
        cur = self._arm_state
        cmd = list(target)
        if cur is not None:
            for j in range(4):
                if abs(cur[j] - target[j]) > 3.0:
                    # los anteriores ya llegaron; este va al objetivo; los demás quietos
                    cmd = list(target[:j + 1]) + [float(round(c)) for c in cur[j + 1:]]
                    break
        last, t = self._hold_sent
        # cada 0.3 s mientras se mueve; quieto en la postura, cada 1 s (best effort)
        period = 1.0 if cmd == list(target) and cur is not None else 0.3
        if cmd != last or now - t >= period:
            self.pub_arm.publish(Float32MultiArray(data=[float(v) for v in cmd]))
            self._hold_sent = (cmd, now)

    # ------------------------------------------------------------ efectos
    def apply(self, effects):
        for e in effects:
            if e.kind == 'nav':
                self.send_nav(e)
            elif e.kind == 'pick':
                self.send_pick(e.color)
            elif e.kind == 'place':
                self.send_place(e.color, e.fallback)
            elif e.kind == 'cancel_action':
                self.cancel_action()
        self._flush_log()
        if effects or self.m.state != self._last_published:
            self.publish_state()

    def send_nav(self, e: Effect):
        cmd = NavCommand(mode=e.mode, target_color=e.color, reset_map=e.reset_map,
                         reset_pose=e.reset_pose)
        self.pub_cmd.publish(cmd)
        self.get_logger().info(f'-> navegación: modo {e.mode} "{e.color}" '
                               f'reset_map={e.reset_map} reset_pose={e.reset_pose}')

    def send_pick(self, color: str):
        det = self.cubes.get(color)
        goal = PickPlace.Goal(mode=PickPlace.Goal.PICK)
        if det is None:
            if self.m.p.grasp_need_cube:
                self._action_failed('no hay detección del cubo para el PICK')
                return
            # postura fija: manipulation no usa el punto
            self.get_logger().info(f'-> brazo: PICK {color} con la postura fija')
            self._send_goal(goal)
            return
        goal.target = PointStamped(header=det.header, point=det.position)
        self.get_logger().info(f'-> brazo: PICK {color} en ({det.position.x:.3f}, '
                               f'{det.position.y:.3f}, {det.position.z:.3f}) '
                               f'[{det.header.frame_id}]')
        self._send_goal(goal)

    def send_place(self, color: str, fallback: bool = False):
        goal = PickPlace.Goal(mode=PickPlace.Goal.PLACE)
        how = 'pose fija'
        dep: Optional[DepositDetection] = self.deposits.get(color) if self.use_deposit else None
        if fallback:
            pass                                  # reintento: postura fija
        elif dep is not None and (self.now() - Time.from_msg(dep.header.stamp).nanoseconds
                                  * 1e-9) <= self.deposit_fresh:
            goal.target = PointStamped(header=dep.header, point=dep.position)
            how = 'canasto detectado'
        elif color in self.deposit_points:
            x, y, z = self.deposit_points[color]
            goal.target.header.frame_id = self.deposit_frame
            goal.target.header.stamp = self.get_clock().now().to_msg()
            goal.target.point.x, goal.target.point.y, goal.target.point.z = x, y, z
            how = f'punto configurado ({x:.2f}, {y:.2f}, {z:.2f}) [{self.deposit_frame}]'
        # frame_id vacío = manipulation usa la pose fija poses.place
        self.get_logger().info(f'-> brazo: PLACE {color}: {how}')
        self._send_goal(goal)

    def _send_goal(self, goal):
        if not self.arm.server_is_ready():
            self._action_failed('el servidor /pick_place no está disponible')
            return
        fut = self.arm.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self._action_failed('/pick_place rechazó el goal')
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        self.goal_handle = None
        res = fut.result().result
        self.apply(self.m.on_action_done(bool(res.success), res.message, self.now()))

    def _action_failed(self, why: str):
        self.get_logger().error(why)
        self.apply(self.m.on_action_done(False, why, self.now()))

    def cancel_action(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # ------------------------------------------------------------ estado
    def publish_state(self):
        s = MissionState()
        s.header.stamp = self.get_clock().now().to_msg()
        s.state = self.m.state
        s.target_color = self.m.color
        s.detail = self.m.detail
        self.pub_state.publish(s)
        self._last_published = self.m.state
        m = self.m
        # sin los colores reservados para el final (last): la navegación no sigue sus
        # flechas hasta que sean los únicos que faltan
        pending = m.pending_colors() if m.t_start is not None else list(m.p.order)
        self.pub_pending.publish(String(data=','.join(pending)))

    def _flush_log(self):
        for _t, text in self.m.log[self._log_len:]:
            self.get_logger().info(text)
        self._log_len = len(self.m.log)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
