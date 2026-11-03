#!/usr/bin/env python3
"""
Hace de caid_mission para probar la navegación sin RViz: para rojo, verde y azul
manda EXPLORE, APPROACH y RETURN, y espera los estados 11, 7 y 5 (como la prueba
manual del README de caid_navigation).

Uso (con navigation_node y json_maze.py corriendo, por ejemplo con
maze_sim.launch.xml):
    ros2 run caid_simulation probar_navegacion.py [--timeout 300]
Sale con código 1 si algún paso falla.
"""
import argparse
import sys
import time

from caid_interfaces.msg import NavCommand, NavStatus
import rclpy

FINALES = (NavStatus.APPROACH_FAILED, NavStatus.EXPLORED_ALL, NavStatus.NO_ROUTE)
PASOS = ((NavCommand.EXPLORE, NavStatus.TARGET_FOUND),
         (NavCommand.APPROACH, NavStatus.APPROACH_DONE),
         (NavCommand.RETURN, NavStatus.AT_START))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--timeout', type=float, default=300.0, help='s por paso')
    a, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    n = rclpy.create_node('probar_navegacion')
    pub = n.create_publisher(NavCommand, '/navigation/command', 10)
    st = {}
    n.create_subscription(NavStatus, '/navigation/status', lambda m: st.update(m=m), 10)

    t0 = time.time()
    while 'm' not in st and time.time() - t0 < 20:
        rclpy.spin_once(n, timeout_sec=0.1)
    if 'm' not in st:
        print('No llega /navigation/status: ¿está corriendo navigation_node?')
        sys.exit(1)
    time.sleep(1.0)

    ok = True
    for i, col in enumerate(('red', 'green', 'blue')):
        for modo, espera in PASOS:
            cmd = NavCommand(mode=modo, target_color=col if modo != NavCommand.RETURN else '',
                             reset_map=(i == 0 and modo == NavCommand.EXPLORE),
                             reset_pose=(i > 0 and modo == NavCommand.EXPLORE))
            st.pop('m', None)
            pub.publish(cmd)
            t = time.time()
            fin = None
            while time.time() - t < a.timeout:
                rclpy.spin_once(n, timeout_sec=0.1)
                m = st.get('m')
                if m and (m.state == espera or m.state in FINALES):
                    fin = m
                    break
            if fin is None or fin.state != espera:
                print(f'{col} modo {modo}: FALLA (estado {fin.state if fin else "timeout"}, '
                      f'esperaba {espera}' + (f', {fin.detail}' if fin and fin.detail else '')
                      + ')', flush=True)
                ok = False
                break
            print(f'{col} modo {modo}: OK estado {espera} en celda ({fin.cell_x},{fin.cell_y}), '
                  f'{fin.cells_visited} celdas visitadas, {time.time() - t:.0f} s', flush=True)
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
