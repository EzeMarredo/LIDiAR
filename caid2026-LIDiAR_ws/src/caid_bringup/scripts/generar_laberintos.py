#!/usr/bin/env python3
"""
Genera laberintos .world para la simulación con los scripts del compañero.

    generar_laberintos.py --scripts <carpeta con caid_05/caid_04> --salida ~/laberintos \
        --semillas 100 200 300 -- --preset alta --columnas 9 --filas 13 --islas 7

Lo que va después de "--" se le pasa tal cual a caid_05_generar_laberinto.py.

Diferencia con correrlos a mano: caid_05 descarta los laberintos cuyas
bifurcaciones no se pueden señalizar con la regla vieja de flechas (pared
lateral, función senalizable). Como fake_maze recoloca las flechas como dice el
reglamento (arrows:=frente, en la pared de enfrente), ese filtro sobra y, con
muchas islas, hace que casi todas las semillas fallen (o que varias semillas
terminen en el mismo laberinto, porque reintenta con la siguiente). Acá se
desactiva. El .world se arma con la grilla final (38 cm libres + 2 de pared).
"""

import argparse
import importlib.util
import os
import subprocess
import sys


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    argv = sys.argv[1:]
    gen_args = []
    if '--' in argv:
        k = argv.index('--')
        argv, gen_args = argv[:k], argv[k + 1:]
    ap = argparse.ArgumentParser()
    ap.add_argument('--scripts', required=True, help='carpeta con caid_05 y caid_04')
    ap.add_argument('--salida', default='~/laberintos')
    ap.add_argument('--semillas', type=int, nargs='+', default=[1])
    ap.add_argument('--prefijo', default='lab')
    a = ap.parse_args(argv)
    out = os.path.expanduser(a.salida)
    os.makedirs(out, exist_ok=True)
    gen = load(os.path.join(a.scripts, 'caid_05_generar_laberinto.py'), 'caid_05')
    gen.senalizable = lambda lab, ruta: True
    conv = os.path.join(a.scripts, 'caid_04_a_world.py')
    for s in a.semillas:
        js = os.path.join(out, f'{a.prefijo}_{s}.json')
        sys.argv = ['caid_05'] + gen_args + ['--semilla', str(s), '--salida', js]
        try:
            gen.main()
        except SystemExit as e:
            if e.code not in (None, 0):
                print(f'semilla {s}: {e.code}')
                continue
        world = os.path.join(out, f'{a.prefijo}_{s}.world')
        subprocess.run([sys.executable, conv, '--entrada', js, '--ancho', '0.38',
                        '--espesor', '0.02', '--altura-chasis', '0.10',
                        '--depositos-en', 'piso', '--salida', world],
                       check=True, stdout=subprocess.DEVNULL)
        print(f'-> {world}')


if __name__ == '__main__':
    main()
