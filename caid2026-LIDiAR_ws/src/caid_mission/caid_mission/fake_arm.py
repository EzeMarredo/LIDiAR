"""
Brazo falso: servidor de la acción /pick_place para probar la misión sin hardware.

Con la simulación de navegación (fake_maze) permite correr la prueba completa:
    ros2 launch caid_bringup sim_mission.launch.xml

Parámetros
    pick_time, place_time   duración simulada de cada maniobra (s)
    pick_fail_first         cantidad de PICK que fallan al principio (para ver
                            el reintento de la misión en RViz / en el log)
"""

import time

from caid_interfaces.action import PickPlace
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class FakeArm(Node):

    def __init__(self):
        super().__init__('fake_arm')
        self.pick_time = float(self.declare_parameter('pick_time', 3.0).value)
        self.place_time = float(self.declare_parameter('place_time', 2.0).value)
        self.fail_left = int(self.declare_parameter('pick_fail_first', 0).value)
        # la referencia se guarda: si no, el servidor se destruye por el recolector
        self._server = ActionServer(self, PickPlace, 'pick_place', execute_callback=self.execute,
                                    cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                    callback_group=ReentrantCallbackGroup())
        self.get_logger().info('fake_arm listo (acción /pick_place)')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def execute(self, gh):
        g = gh.request
        pick = g.mode == PickPlace.Goal.PICK
        dur = self.pick_time if pick else self.place_time
        stages = ['bajando', 'cerrando pinza', 'levantando'] if pick else ['soltando']
        # reloj de ROS (con use_sim_time, el simulado): el grupo reentrante deja que
        # /clock se siga procesando mientras esto espera
        t0 = self._now()
        for st in stages:
            gh.publish_feedback(PickPlace.Feedback(stage=st))
            while self._now() - t0 < dur * (stages.index(st) + 1) / len(stages):
                if gh.is_cancel_requested:
                    gh.canceled()
                    return PickPlace.Result(success=False, message='cancelado')
                time.sleep(0.005)
        res = PickPlace.Result()
        if pick and self.fail_left > 0:
            self.fail_left -= 1
            gh.abort()
            res.success, res.message = False, 'fake: no veo el cubo en la pinza'
        else:
            gh.succeed()
            res.success = True
            res.message = 'fake: cubo agarrado' if pick else 'fake: cubo depositado'
            if pick:
                p = g.target.point
                frame = g.target.header.frame_id
                res.message += f' en ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) [{frame}]'
        self.get_logger().info(res.message)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = FakeArm()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
