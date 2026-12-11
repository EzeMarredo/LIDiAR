"""
Nodo de manipulación: acción PickPlace para el brazo 3GDL del Armadillo.

Agarre (grasp.mode):
    pose  postura fija (poses.grasp): el robot se acerca hasta que el cubo queda a la
          distancia de agarre del ultrasónico frontal (navegación) y el brazo baja
          siempre al mismo lugar. Secuencia: si la pinza está cerrada la abre; mueve
          base, hombro y codo de a UN servo por vez (motion.order) hasta poses.grasp;
          cierra la pinza; vuelve a poses.carry.
    ik    cinemática inversa al punto que da la percepción (necesita la geometría
          del brazo medida).
Todos los movimientos de varias articulaciones van de a un servo por vez si
motion.sequential (así el brazo no se traba). Base: los ángulos dentro de
base.keepout (tapan la ESP32-CAM) se rechazan, salvo los de base.allowed (90: al
frente, con el brazo arriba pasa por encima de la cámara).
"""

import threading
import time

from caid_interfaces.action import PickPlace
from caid_interfaces.msg import CubeDetection
from caid_manipulation.arm_kinematics import (
    ArmGeometry, IKError, inverse_kinematics, joint_to_servo, ServoCalib)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray
from tf2_geometry_msgs import do_transform_point
import tf2_ros

JOINTS = ('base', 'shoulder', 'elbow')


class Canceled(Exception):
    """El cliente canceló la acción."""


class MotionError(Exception):
    """El brazo no llegó a la posición pedida."""


class ManipulationNode(Node):

    def __init__(self):
        super().__init__('manipulation_node')

        # ---------- parámetros ----------
        self.arm_frame = self._p('arm_frame', 'arm_base_link')
        self.geo = ArmGeometry(
            shoulder_height=float(self._p('geometry.shoulder_height', 0.06)),
            shoulder_offset=float(self._p('geometry.shoulder_offset', 0.0)),
            l1=float(self._p('geometry.l1', 0.10)),
            l2=float(self._p('geometry.l2', 0.12)))
        self.elbow_up = bool(self._p('elbow_up', True))
        self.calib = {
            j: ServoCalib(
                offset_deg=float(self._p(f'servo.{j}.offset_deg', 90.0)),
                sign=float(self._p(f'servo.{j}.sign', 1.0)),
                min_deg=float(self._p(f'servo.{j}.min_deg', 0.0)),
                max_deg=float(self._p(f'servo.{j}.max_deg', 180.0)))
            for j in JOINTS}

        self.gripper_open = float(self._p('gripper.open_deg', 90.0))
        self.gripper_closed = float(self._p('gripper.closed_deg', 30.0))
        self.gripper_time = float(self._p('gripper.time', 0.6))

        self.pose_home = self._plist('poses.home', [90.0, 150.0, 30.0])
        self.pose_carry = self._plist('poses.carry', [90.0, 120.0, 60.0])
        self.pose_place = self._plist('poses.place', [90.0, 100.0, 80.0])
        self.pose_grasp = self._plist('poses.grasp', [90.0, 120.0, 70.0])
        self.grasp_mode = str(self._p('grasp.mode', 'ik'))           # pose | ik
        self.sequential = bool(self._p('motion.sequential', True))
        order = [str(j) for j in self._p('motion.order', list(JOINTS))]
        self.order = [JOINTS.index(j) for j in order if j in JOINTS]
        # al volver (levantar con el cubo): primero sube y después gira la base, para no
        # barrer la cámara con el brazo abajo
        back = [str(j) for j in self._p('motion.order_return', ['shoulder', 'elbow', 'base'])]
        self.order_return = [JOINTS.index(j) for j in back if j in JOINTS]
        self.base_keepout = self._plist('base.keepout', [0.0, 0.0])  # [lo, hi]; vacío = no
        self.base_allowed = self._plist('base.allowed', [90.0])

        self.approach_height = float(self._p('approach_height', 0.04))
        self.grasp_z_offset = float(self._p('grasp_z_offset', 0.01))  # mitad del cubo de 20 mm
        # altura sobre la bandeja al soltar
        self.place_height = float(self._p('place_height', 0.05))
        self.max_attempts = int(self._p('max_attempts', 2))

        self.move_timeout = float(self._p('motion.timeout', 3.0))
        self.fallback_time = float(self._p('motion.fallback_time', 1.5))
        self.tol = float(self._p('motion.tolerance_deg', 3.0))
        self.settle_time = float(self._p('motion.settle_time', 0.3))

        self.verify_enabled = bool(self._p('verify.enabled', True))
        self.verify_window = float(self._p('verify.window', 1.0))
        self.verify_roi = self._plist('verify.roi', [100.0, 150.0, 220.0, 240.0])
        self.verify_min_conf = float(self._p('verify.min_confidence', 0.5))

        cmd_topic = self._p('topics.arm_command', '/arm/command')
        state_topic = self._p('topics.arm_state', '/arm/state')
        cube_topic = self._p('topics.cube', '/perception/cube')

        # ---------- estado interno ----------
        self._lock = threading.Lock()
        self._busy = False
        self._arm_state = None     # últimos [base, hombro, codo, pinza] de la ESP32
        self._cube_seen = None     # (t_recepcion, u_centro, v_centro)
        self._joints_deg = list(self.pose_home)
        self._gripper_deg = self.gripper_open

        # ---------- ROS ----------
        self.cmd_pub = self.create_publisher(Float32MultiArray, cmd_topic, 10)
        # /arm/state viene de la ESP32 en best effort
        self.create_subscription(Float32MultiArray, state_topic, self._on_state,
                                 qos_profile_sensor_data)
        self.create_subscription(CubeDetection, cube_topic, self._on_cube, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._server = ActionServer(
            self, PickPlace, 'pick_place',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

        self.get_logger().info('manipulation_node listo (acción /pick_place)')

    # ---------- helpers de parámetros ----------
    def _p(self, name, default):
        # dynamic_typing evita el error de "90" (int) vs 90.0 (double) en el yaml
        desc = ParameterDescriptor(dynamic_typing=True)
        return self.declare_parameter(name, default, desc).value

    def _plist(self, name, default):
        return [float(v) for v in self._p(name, default)]

    # ---------- callbacks de topics ----------
    def _on_state(self, msg):
        if len(msg.data) >= 4:
            self._arm_state = list(msg.data[:4])

    def _on_cube(self, msg):
        if not msg.found or msg.confidence < self.verify_min_conf:
            return
        cu = msg.u + msg.width / 2.0     # u, v son la esquina sup. izq. → paso al centro
        cv = msg.v + msg.height / 2.0
        self._cube_seen = (self.get_clock().now(), cu, cv)

    # ---------- acción ----------
    def _on_goal(self, _goal):
        with self._lock:
            if self._busy:
                self.get_logger().warn('Goal rechazado: ya hay uno en curso')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        g = gh.request
        result = PickPlace.Result()
        try:
            if g.mode == PickPlace.Goal.PICK:
                ok, msg = self._do_pick(gh, g.target)
            elif g.mode == PickPlace.Goal.PLACE:
                ok, msg = self._do_place(gh, g.target)
            else:
                ok, msg = False, f'modo desconocido: {g.mode}'
        except Canceled:
            gh.canceled()
            result.success, result.message = False, 'cancelado'
            return result
        except (IKError, MotionError, tf2_ros.TransformException) as e:
            ok, msg = False, str(e)
        finally:
            self._busy = False

        result.success, result.message = ok, msg
        if ok:
            gh.succeed()
            self.get_logger().info(f'OK: {msg}')
        else:
            gh.abort()
            self.get_logger().error(f'Falló: {msg}')
        return result

    # ---------- secuencias ----------
    def _do_pick(self, gh, target):
        if self.grasp_mode == 'pose':
            return self._do_pick_pose(gh)
        if not target.header.frame_id:
            return False, 'PICK necesita target con frame_id'
        p = self._to_arm_frame(target)
        z = p.z + self.grasp_z_offset
        # Calculo todo ANTES de mover: si no alcanza, falla sin tocar nada
        pre = self._ik_servo(p.x, p.y, z + self.approach_height)
        grasp = self._ik_servo(p.x, p.y, z)

        for attempt in range(1, self.max_attempts + 1):
            self._feedback(gh, f'intento {attempt}: abriendo pinza')
            self._set_gripper(gh, self.gripper_open)
            self._feedback(gh, 'pre-agarre')
            self._move_joints(gh, pre)
            self._feedback(gh, 'bajando')
            self._move_joints(gh, grasp)
            self._feedback(gh, 'cerrando pinza')
            self._set_gripper(gh, self.gripper_closed)
            self._feedback(gh, 'levantando')
            self._move_joints(gh, pre)            # subida vertical primero
            self._move_joints(gh, self.pose_carry)
            self._feedback(gh, 'verificando')
            if self._verify(gh):
                return True, f'cubo agarrado (intento {attempt})'
            self.get_logger().warn(f'Intento {attempt}: no veo el cubo en la pinza')

        self._set_gripper(gh, self.gripper_open)
        self._move_joints(gh, self.pose_home)
        return False, 'no pude verificar el agarre'

    def _do_pick_pose(self, gh):
        """Agarre frontal con la postura fija (el cubo ya está a distancia de agarre)."""
        for pose in (self.pose_grasp, self.pose_carry):
            self._check_pose(pose)
        for attempt in range(1, self.max_attempts + 1):
            self._open_if_closed(gh)
            self._feedback(gh, f'intento {attempt}: bajando a la postura de agarre')
            self._move_joints(gh, self.pose_grasp)
            self._feedback(gh, 'cerrando pinza')
            self._set_gripper(gh, self.gripper_closed)
            self._feedback(gh, 'levantando')
            self._move_joints(gh, self.pose_carry, self.order_return)
            self._feedback(gh, 'verificando')
            if self._verify(gh):
                return True, f'cubo agarrado (intento {attempt})'
            self.get_logger().warn(f'Intento {attempt}: no veo el cubo en la pinza')
        self._set_gripper(gh, self.gripper_open)
        self._move_joints(gh, self.pose_home, self.order_return)
        return False, 'no pude verificar el agarre'

    def _open_if_closed(self, gh):
        """Antes de agarrar: si la pinza no está abierta, abrirla primero."""
        st = self._arm_state
        now = st[3] if st is not None else self._gripper_deg
        if abs(now - self.gripper_open) > self.tol:
            self._feedback(gh, 'la pinza estaba cerrada: la abro')
            self._set_gripper(gh, self.gripper_open)

    def _check_pose(self, pose):
        """Rechaza una postura con la base donde tapa la cámara (base.keepout)."""
        lo, hi = (self.base_keepout + [0.0, 0.0])[:2]
        b = pose[0]
        if hi > lo and lo < b < hi and all(abs(b - a) > 0.5 for a in self.base_allowed):
            raise MotionError(f'base a {b:.0f}°: tapa la cámara (zona {lo:.0f}-{hi:.0f}°)')

    def _do_place(self, gh, target):
        if target.header.frame_id:
            p = self._to_arm_frame(target)
            above = self._ik_servo(p.x, p.y, p.z + self.place_height)
            self._feedback(gh, 'yendo sobre la bandeja')
            self._move_joints(gh, above)
        else:
            self._check_pose(self.pose_place)
            self._feedback(gh, 'yendo a pose fija de depósito')
            self._move_joints(gh, self.pose_place)
        self._feedback(gh, 'soltando')
        self._set_gripper(gh, self.gripper_open)
        self._feedback(gh, 'volviendo a home')
        self._move_joints(gh, self.pose_home)
        return True, 'cubo depositado'

    def _verify(self, gh):
        if not self.verify_enabled:
            return True
        t0 = self.get_clock().now()
        u_min, v_min, u_max, v_max = self.verify_roi
        deadline = time.monotonic() + self.verify_window
        while time.monotonic() < deadline:
            self._check_cancel(gh)
            seen = self._cube_seen
            if seen and seen[0] >= t0 and u_min <= seen[1] <= u_max and v_min <= seen[2] <= v_max:
                return True
            time.sleep(0.05)
        return False

    # ---------- movimiento ----------
    def _ik_servo(self, x, y, z):
        q = inverse_kinematics(self.geo, x, y, z, self.elbow_up)
        return [joint_to_servo(a, self.calib[j]) for a, j in zip(q, JOINTS)]

    def _to_arm_frame(self, ps):
        if ps.header.frame_id == self.arm_frame:
            return ps.point
        tf = self.tf_buffer.lookup_transform(
            self.arm_frame, ps.header.frame_id, Time(), timeout=Duration(seconds=0.5))
        return do_transform_point(ps, tf).point

    def _send(self):
        msg = Float32MultiArray()
        msg.data = [float(v) for v in (*self._joints_deg, self._gripper_deg)]
        self.cmd_pub.publish(msg)

    def _move_joints(self, gh, joints_deg, order=None):
        """Lleva base, hombro y codo a joints_deg; de a un servo si motion.sequential."""
        if not self.sequential:
            self._move_to(gh, joints_deg)
            return
        for i in (order or self.order):
            if abs(self._joints_deg[i] - joints_deg[i]) > 0.5 or (
                    self._arm_state is not None
                    and abs(self._arm_state[i] - joints_deg[i]) > self.tol):
                step = list(self._joints_deg)
                step[i] = joints_deg[i]
                self._move_to(gh, step)
        self._move_to(gh, joints_deg)

    def _move_to(self, gh, joints_deg):
        self._joints_deg = list(joints_deg)
        self._send()
        start = time.monotonic()
        while time.monotonic() - start < self.move_timeout:
            self._check_cancel(gh)
            st = self._arm_state
            if st is None:
                # Sin feedback de la ESP32 (arm.c todavía no publica): avanzo por tiempo
                if time.monotonic() - start > self.fallback_time:
                    self.get_logger().warn(
                        'Sin /arm/state, avanzo por tiempo', throttle_duration_sec=10.0)
                    return
            elif all(abs(st[i] - joints_deg[i]) <= self.tol for i in range(3)):
                time.sleep(self.settle_time)
                return
            time.sleep(0.05)
        raise MotionError(f'el brazo no llegó a {[round(v, 1) for v in joints_deg]}')

    def _set_gripper(self, gh, deg):
        # La pinza se espera por tiempo: al agarrar, el cubo puede frenarla
        self._gripper_deg = deg
        self._send()
        end = time.monotonic() + self.gripper_time
        while time.monotonic() < end:
            self._check_cancel(gh)
            time.sleep(0.05)

    def _feedback(self, gh, stage):
        self._check_cancel(gh)
        fb = PickPlace.Feedback()
        fb.stage = stage
        gh.publish_feedback(fb)
        self.get_logger().info(stage)

    @staticmethod
    def _check_cancel(gh):
        if gh.is_cancel_requested:
            raise Canceled()


def main(args=None):
    rclpy.init(args=args)
    node = ManipulationNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
