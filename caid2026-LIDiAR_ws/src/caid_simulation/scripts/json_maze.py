#!/usr/bin/env python3
"""
fake_maze (de caid_navigation) con un laberinto leído de un JSON de mazes/.

No duplica fake_maze: reemplaza su laberinto escrito a mano (PASSAGES, CUBES,
ARROWS) por el del JSON y lo lanza igual. Prueba solo la navegación: las flechas
llegan ya detectadas a /perception/arrows, sin cámara ni percepción.

Conversión JSON -> fake_maze
  JSON: celda (fila, col), fila 0 al norte, inicio en la fila de abajo.
  fake_maze: celda (x, y), y = +norte; (0, 0) = zona de inicio AFUERA del
  laberinto y (0, 1) = celda de inicio del JSON.
      x = col - col_inicio,   y = filas - fila
Flechas: en cada bifurcación (>= 3 salidas, contando la entrada) del camino más
corto inicio -> cubo, una flecha del color del cubo hacia donde sigue el camino
(la misma regla que caid_04_a_world.py --flechas-auto).

Uso:
    ros2 launch caid_simulation maze_sim.launch.xml maze:=laberinto_2.json
    ros2 run caid_simulation json_maze.py --maze <ruta.json> [--cubos rojo:3,1 verde:1,3 azul:6,5]
"""
import argparse
from collections import deque
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory
from caid_navigation import fake_maze

COLOR = {'rojo': 'red', 'verde': 'green', 'azul': 'blue'}
# laberinto_caminos.json no trae cubos: los mismos que caid_laberinto.world
CUBOS_POR_DEFECTO = {'rojo': (3, 1), 'verde': (1, 3), 'azul': (6, 5)}


def convertir(lab, cubos):
    """JSON -> (PASSAGES, CUBES, ARROWS) en coordenadas de fake_maze."""
    M = lab['matriz']
    R, C = len(lab['tipos']), len(lab['tipos'][0])
    fi, ci = lab['inicio']
    a_xy = lambda f, c: (c - ci, R - f)                  # (fila, col) -> (x, y)

    def libre(f, c):
        return 0 <= f < R and 0 <= c < C and M[2 * f + 1][2 * c + 1] == 0

    pasos = [(fake_maze.START, a_xy(fi, ci))]            # entrada
    for f in range(R):
        for c in range(C):
            if not libre(f, c):
                continue
            if libre(f, c + 1) and M[2 * f + 1][2 * c + 2] == 0:     # este
                pasos.append((a_xy(f, c), a_xy(f, c + 1)))
            if libre(f + 1, c) and M[2 * f + 2][2 * c + 1] == 0:     # sur
                pasos.append((a_xy(f, c), a_xy(f + 1, c)))

    vecinos = {}
    for a, b in pasos:
        vecinos.setdefault(a, []).append(b)
        vecinos.setdefault(b, []).append(a)

    cubes, arrows = {}, {}
    for col, (f, c) in cubos.items():
        meta = a_xy(f, c)
        cubes[meta] = COLOR[col]
        padre, cola = {fake_maze.START: None}, deque([fake_maze.START])
        while cola:
            cur = cola.popleft()
            for nb in vecinos.get(cur, ()):
                if nb not in padre:
                    padre[nb] = cur
                    cola.append(nb)
        if meta not in padre:
            print(f'AVISO: el cubo {col} en ({f},{c}) no es alcanzable', file=sys.stderr)
            continue
        ruta = [meta]
        while padre[ruta[-1]] is not None:
            ruta.append(padre[ruta[-1]])
        ruta.reverse()
        for cel, sig in zip(ruta, ruta[1:]):
            if len(vecinos[cel]) >= 3:                   # bifurcación
                d = fake_maze.DXY.index((sig[0] - cel[0], sig[1] - cel[1]))
                arrows[(cel, COLOR[col])] = d
    return pasos, cubes, arrows


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--maze', default='laberinto_2.json',
                    help='ruta al JSON, o nombre de un archivo de mazes/ del paquete')
    ap.add_argument('--cubos', nargs='*', default=[], help='color:fila,col (pisa los del JSON)')
    a, ros_args = ap.parse_known_args()

    ruta = a.maze
    if not os.path.exists(ruta):
        ruta = os.path.join(get_package_share_directory('caid_simulation'), 'mazes', a.maze)
    with open(ruta) as fh:
        lab = json.load(fh)
    cubos = {k: tuple(v) for k, v in lab.get('cubos', CUBOS_POR_DEFECTO).items()}
    for spec in a.cubos:
        col, rc = spec.split(':')
        cubos[col] = tuple(int(v) for v in rc.split(','))

    fake_maze.PASSAGES, fake_maze.CUBES, fake_maze.ARROWS = convertir(lab, cubos)
    print(f'{os.path.basename(ruta)}: {len(fake_maze.PASSAGES)} pasos, '
          f'cubos {fake_maze.CUBES}, {len(fake_maze.ARROWS)} flechas')
    fake_maze.main(ros_args)


if __name__ == '__main__':
    main()
