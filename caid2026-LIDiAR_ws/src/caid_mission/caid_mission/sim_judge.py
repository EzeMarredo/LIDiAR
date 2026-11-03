"""
Juez de la simulación: espera el final de la misión y anota el resultado.

Escucha /mission/state. Cuando la misión llega a DONE o ERROR, o se vence el
tiempo, agrega una línea al CSV de resultados y termina; en sim_mission.launch
eso cierra todo el launch (on_exit="shutdown"), así un script puede correr un
laberinto tras otro sin intervención.

    laberinto, resultado, segundos, entregados, detalle

Parámetros: label (nombre del laberinto), results (ruta del CSV; vacío = solo
log), timeout (s).
"""

import csv
import os
import time

from caid_interfaces.msg import MissionState
from caid_mission.mission_logic import DONE, ERROR, IDLE, STATE_NAMES
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class SimJudge(Node):

    def __init__(self):
        super().__init__('sim_judge')
        self.label = os.path.basename(str(self.declare_parameter('label', '').value)) \
            or 'laberinto del código'
        self.results = os.path.expanduser(str(self.declare_parameter('results', '').value))
        self.timeout = float(self.declare_parameter(
            'timeout', 1800.0, ParameterDescriptor(dynamic_typing=True)).value)
        self.t_launch = time.monotonic()
        self.t_start = None
        self.last = None
        self.states = []
        self.finished = False
        self.create_subscription(MissionState, '/mission/state', self.on_state, 10)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(f'juez: "{self.label}", límite {self.timeout:.0f} s')

    def on_state(self, msg: MissionState):
        if self.finished:
            return
        self.last = msg
        if msg.state != IDLE and self.t_start is None:
            self.t_start = time.monotonic()
        name = STATE_NAMES.get(msg.state, str(msg.state))
        if not self.states or self.states[-1] != name:
            self.states.append(name)
        if msg.state in (DONE, ERROR):
            self.finish('DONE' if msg.state == DONE else 'ERROR', msg.detail)

    def on_timer(self):
        if self.finished:
            return
        t0 = self.t_start if self.t_start is not None else self.t_launch
        if time.monotonic() - t0 > self.timeout:
            detail = self.last.detail if self.last else 'la misión nunca arrancó'
            self.finish('TIMEOUT', f'{detail} (estados: {" > ".join(self.states[-8:])})')

    def finish(self, result, detail):
        self.finished = True
        t0 = self.t_start if self.t_start is not None else self.t_launch
        secs = time.monotonic() - t0
        delivered = ''
        if 'entregados:' in detail:
            delivered = detail.split('entregados:', 1)[1].split(';')[0].strip()
        log = self.get_logger().info if result == 'DONE' else self.get_logger().error
        log(f'RESULTADO {self.label}: {result} en {secs:.0f} s | {detail}')
        if self.results:
            new = not os.path.exists(self.results)
            with open(self.results, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['laberinto', 'resultado', 'segundos', 'entregados', 'detalle'])
                w.writerow([self.label, result, f'{secs:.0f}', delivered, detail])
        raise SystemExit(0 if result == 'DONE' else 1)


def main(args=None):
    rclpy.init(args=args)
    node = SimJudge()
    code = 0
    try:
        rclpy.spin(node)
    except SystemExit as e:
        code = int(e.code or 0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
