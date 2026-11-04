"""
Resumen de los resultados de sim_batch.sh (CSV de sim_judge).

    ros2 run caid_mission sim_summary [~/caid_sim_resultados.csv] [--por-laberinto]

Agrupa las corridas por configuración de fallas (la columna tag sin la semilla)
y muestra, para cada grupo: corridas, tasa de éxito (DONE con los 3 cubos),
cubos entregados en promedio, tiempo medio, percentil 90 y máximo de las
exitosas, y cuáles fallaron (PARCIAL = terminó sin algún cubo). Con
--por-laberinto separa además por laberinto. Las filas viejas (sin columna
tag) cuentan como "sin tag".
"""

import csv
import os
import sys


def _group(tag: str) -> str:
    return tag.split('|semilla')[0] if tag else 'sin tag'


def _delivered(r) -> int:
    """Cubos entregados según la columna 'entregados' (lista de colores)."""
    e = r.get('entregados', '')
    return sum(c in e for c in ('red', 'green', 'blue'))


def _pct(values, q):
    v = sorted(values)
    if not v:
        return float('nan')
    k = min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))
    return v[k]


def summarize(rows, by_maze=False):
    groups = {}
    for r in rows:
        key = (_group(r.get('tag', '')), r['laberinto'] if by_maze else '')
        groups.setdefault(key, []).append(r)
    lines = []
    head = f'{"fallas":34s}{"laberinto":20s}' if by_maze else f'{"fallas":34s}'
    lines.append(head + f'{"n":>4s}{"éxito":>8s}{"cubos":>7s}{"t medio":>9s}{"p90":>7s}{"máx":>7s}'
                        '  fallas')
    for (g, maze), rs in sorted(groups.items()):
        # éxito = DONE con los 3 cubos (DONE también puede ser "sin entregar: [...]")
        ok = [r for r in rs if r['resultado'] == 'DONE' and 'sin entregar' not in r['detalle']]
        cubes = sum(_delivered(r) for r in rs) / len(rs)
        t = [float(r['segundos']) for r in ok]
        bad = [f'{r["laberinto"]}:{r["resultado"] if r["resultado"] != "DONE" else "PARCIAL"}'
               for r in rs if r not in ok]
        mean = sum(t) / len(t) if t else float('nan')
        row = f'{g:34s}{maze:20s}' if by_maze else f'{g:34s}'
        row += (f'{len(rs):4d}{100.0 * len(ok) / len(rs):7.0f}%{cubes:7.2f}{mean:9.0f}'
                f'{_pct(t, 0.9):7.0f}{max(t) if t else float("nan"):7.0f}  ')
        lines.append(row + (', '.join(bad[:4]) + (' ...' if len(bad) > 4 else '')))
    return lines


def read_rows(path):
    with open(path, newline='') as f:
        rd = csv.reader(f)
        header = next(rd, None)
        if not header:
            return []
        cols = ['laberinto', 'resultado', 'segundos', 'entregados', 'detalle', 'tag']
        return [dict(zip(cols, row)) for row in rd if len(row) >= 5]


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    by_maze = '--por-laberinto' in argv
    paths = [a for a in argv if not a.startswith('--')] or ['~/caid_sim_resultados.csv']
    rows = []
    for p in paths:
        rows += read_rows(os.path.expanduser(p))
    if not rows:
        print('sin resultados')
        return 1
    print('\n'.join(summarize(rows, by_maze)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
