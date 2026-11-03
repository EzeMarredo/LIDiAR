#!/usr/bin/env python3
"""
CAID 2026 - CÓDIGO 4: Conversor laberinto (JSON) -> mundo de Gazebo (.world / SDF)
==================================================================================
Lee laberinto_caminos.json (Código 2) y escribe un .world en formato SDF 1.9
para Gazebo (gz sim, Harmonic: el que acompaña a ROS 2 Jazzy).

Convenciones del mundo
  * Origen en la esquina inferior-izquierda del laberinto, X = este, Y = norte.
    La fila 0 de la matriz queda al NORTE; el inicio queda abajo (como en tu
    captura) y el robot debe spawnear mirando al norte (yaw = +90°).
  * Ancho LIBRE de pasillo = --ancho (0.32 m). Las paredes tienen --espesor, así
    que el paso entre ejes es ancho + espesor y el pasillo libre queda exacto.
  * Paredes: --alto-pared (0.20 m, reglamento Art. 15).
  * Islas: bloques grises. --isla-base los eleva del piso (p. ej. a la altura del
    chasis, para que los HC-SR04 los vean) y --isla-alto fija su altura.
  * Piso del laberinto todo gris, sin baldosas de color. Se pueden volver a
    poner con MARCAR_INICIO (verde), MARCAR_META (azul) y MARCAR_PROHIBIDAS
    (roja). Sin MARCAR_PROHIBIDAS, las zonas prohibidas del JSON no existen: son
    celdas comunes.
  * El perímetro queda ABIERTO en la celda de inicio (entrada del laberinto).
  * Cubos de 20 mm (--cubos rojo:f,c ...): cada uno sobre su propio CILINDRO
    NEGRO a la altura del chasis (ALTURA_CHASIS).
  * Depósitos: rojo -> Depósito 1, verde -> 2, azul -> 3. Por defecto van
    AFUERA del laberinto, en fila frente a la entrada (DEPOSITOS_AFUERA):
    mirando la entrada desde afuera, 1 a la izquierda, 2 al centro y 3 a la
    derecha, a DEPOSITO_DIST de la pared y separados DEPOSITO_SEP. Con
    --depositos rojo:f,c (o rojo:afuera) se eligen a mano. Bandeja cuadrada del color del cubo (DEPOSITO_LADO) sobre un
    cilindro negro, con la cara de arriba a la altura del chasis: el robot no
    tiene que llegar al piso ni para agarrar ni para depositar.
  * Si el JSON trae "cubos" / "depositos" (los escribe caid_05_generar_laberinto.py)
    se usan esos, salvo que se pasen por línea de comandos.
  * Flechas (guían al robot hacia el cubo de su mismo color; el largo indica
    cuántos segmentos rectos faltan antes de la curva: 1 / 2 / 3 o más). Van en
    la PARED a la altura del chasis (como dice la web), NO sobre cilindros.
      --flechas color:fila,col:sentido:largo:pared   (a mano)
      --flechas-auto   las genera sola en cada bifurcación del camino
                       inicio -> cubo, para cada cubo de --cubos. Siempre en
                       pared: si la celda no tiene pared lateral, usa la de la
                       celda siguiente; varias flechas en la misma pared se
                       acomodan una al lado de la otra.
      sentido = arriba | abajo | izq | der  (visto desde el pasillo, de frente)
      largo   = 1 | 2 | 3 (cuerpo de 30 / 60 / 100 mm)
      pared   = N | E | S | O | PISO   (PISO: en el suelo; sentido = brújula del mapa)
      --inclinacion-max 30   gira cada flecha un ángulo al azar dentro de ±30°
                             sobre la pared (el reglamento lo permite entre fases)

Uso:
    python3 caid_04_a_world.py
    python3 caid_04_a_world.py --salida caid.world --isla-base 0.05 --isla-alto 0.10
    python3 caid_04_a_world.py --cubos rojo:3,1 verde:1,3 azul:6,5 --flechas-auto
    python3 caid_04_a_world.py --cubos rojo:3,1 --flechas rojo:3,3:der:2:N
    python3 caid_04_a_world.py --entrada laberinto_2.json --flechas-auto \
        --inclinacion-max 30 --salida caid_laberinto_2.world
    gz sim -r caid.world
"""
import argparse
import json
import math
import os
import random
import re
from xml.sax.saxutils import escape

# =====================================================================
# CONFIGURACIÓN
# =====================================================================
ENTRADA = "laberinto_caminos.json"
SALIDA = "caid_laberinto.world"
ANCHO_LIBRE = 0.32       # m, pasillo libre entre caras de pared
ESPESOR = 0.02           # m, espesor de pared
ALTO_PARED = 0.20        # m
ISLA_ALTO = 0.20         # m, altura del bloque de la isla
ISLA_BASE = 0.0          # m, separación del piso (0 = apoyada en el piso)
LADO_CUBO = 0.02         # m (20 mm)

# ---------------------------------------------------------------------
# ALTURA DEL CHASIS  *** VALOR SUPUESTO - NO TENEMOS EL DATO REAL ***
# Altura (m, desde el piso) a la que van los cubos y las flechas, es decir la
# altura del cilindro negro que los sostiene. El 0.08 es una estimación para
# que los HC-SR04 y la cámara los "vean". MEDIR EL ROBOT Y CAMBIAR ACÁ
# (o usar --altura-chasis 0.xx). Debe ser menor que ALTO_PARED (0.20).
# ---------------------------------------------------------------------
ALTURA_CHASIS = 0.08
CUBOS_EN = "cilindro"    # "cilindro" (sobre pedestal negro) | "piso"
FLECHAS_EN = "pared"     # "pared" (colgada del muro, según la web) | "piso"
PEDESTAL_RADIO = 0.03    # m, radio del cilindro negro de los cubos (supuesto)

# Flecha (medidas del reglamento web, en m)
FLECHA_PUNTA_ANCHO = 0.070
FLECHA_PUNTA_ALTO = 0.050
FLECHA_CUERPO_ANCHO = 0.010
FLECHA_CUERPO_LARGO = {1: 0.030, 2: 0.060, 3: 0.100}   # largo L según distancia
FLECHA_ESPESOR = 0.002   # grosor visual de la lámina
FLECHA_SEP_H = 0.085     # m, corrimiento lateral cuando 2 flechas comparten pared
FLECHA_SEP_V = 0.075     # m, corrimiento vertical para la 3ª y 4ª flecha
MAX_FLECHAS_PARED = 4
ABRIR_INICIO = True      # sin pared exterior en la celda de inicio
MARCAR_META = False      # baldosa azul de la meta (no se usa)
MARCAR_INICIO = False    # baldosa verde del inicio
MARCAR_PROHIBIDAS = False  # baldosas rojas de zonas prohibidas (y se evitan)
PONER_DEPOSITOS = True   # poner los 3 depósitos (con --depositos se ponen igual)
DEPOSITOS_AFUERA = True  # afuera, junto a la entrada (False: celdas del JSON)
DEPOSITO_DIST = 0.45     # m, de la cara exterior de la pared al centro de la bandeja
DEPOSITO_SEP = 0.35      # m, entre centros de bandejas
INCLINACION_MAX = 0.0    # grados; ±30 como máximo según el reglamento

# Depósitos. El reglamento web no da la medida de la bandeja: DEPOSITO_LADO es un
# VALOR SUPUESTO (5 veces el cubo de 20 mm). Cambiar acá o con --deposito-lado.
DEPOSITO_LADO = 0.10     # m, lado de la bandeja cuadrada
DEPOSITO_ESPESOR = 0.006 # m
DEPOSITOS_EN = "cilindro"  # "cilindro" (bandeja a la altura del chasis) | "piso"
NUM_DEPOSITO = {"rojo": 1, "verde": 2, "azul": 3}

COLORES = {
    "piso": (0.7, 0.7, 0.7), "pared": (0.12, 0.12, 0.14),
    "isla": (0.55, 0.55, 0.58), "inicio": (0.15, 0.65, 0.25),
    "meta": (0.15, 0.30, 0.85), "prohibida": (0.85, 0.15, 0.15),
    "pedestal": (0.03, 0.03, 0.03),
    "rojo": (0.9, 0.05, 0.05), "verde": (0.05, 0.8, 0.1), "azul": (0.05, 0.1, 0.9),
}
T_ISLA, T_INICIO, T_META, T_PROHIBIDA = 1, 2, 3, 4


def material(c):
    r, g, b = c
    return f"<ambient>{r} {g} {b} 1</ambient>\n            <diffuse>{r} {g} {b} 1</diffuse>"


def caja_modelo(nombre, x, y, z, sx, sy, sz, color, colision=True, estatico=True,
                masa=None):
    """Un <model> completo (estilo 'un modelo por elemento'), indentado."""
    size = f"<size>{sx:.4f} {sy:.4f} {sz:.4f}</size>"
    col = (f"""
        <collision name="collision">
          <geometry><box>{size}</box></geometry>
        </collision>""" if colision else "")
    iner = ""
    if masa:
        i = masa * sx * sx / 6
        iner = (f"""
        <inertial><mass>{masa}</mass><inertia><ixx>{i:.3e}</ixx><iyy>{i:.3e}</iyy>"""
                f"""<izz>{i:.3e}</izz></inertia></inertial>""")
    return f"""    <model name="{nombre}">
      <static>{str(estatico).lower()}</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">{iner}{col}
        <visual name="visual">
          <geometry><box>{size}</box></geometry>
          <material>
            {material(color)}
          </material>
        </visual>
      </link>
    </model>
"""


def cilindro_modelo(nombre, x, y, z, radio, largo, color, estatico=True):
    """Cilindro vertical (pedestal) con colisión."""
    geom = (f"<geometry><cylinder><radius>{radio:.4f}</radius>"
            f"<length>{largo:.4f}</length></cylinder></geometry>")
    return f"""    <model name="{nombre}">
      <static>{str(estatico).lower()}</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          {geom}
        </collision>
        <visual name="visual">
          {geom}
          <material>
            {material(color)}
          </material>
        </visual>
      </link>
    </model>
"""


def cruz(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def rpy_de_ejes(ex, ey, ez):
    """Ángulos roll-pitch-yaw (convención SDF) de la rotación cuyas columnas son
    los ejes locales ex, ey, ez expresados en el mundo."""
    if abs(ex[2]) < 0.99999:
        return (math.atan2(ey[2], ez[2]), math.asin(-ex[2]), math.atan2(ex[1], ex[0]))
    return (0.0, -math.copysign(math.pi / 2, ex[2]), math.atan2(-ey[0], ey[1]))


def flecha_modelo(nombre, centro, d, n, largo_cuerpo, color, inclinacion=0.0):
    """Flecha como láminas finas (visual, sin colisión).
    centro = punto medio de la flecha sobre la superficie; d = dirección en la que
    apunta; n = normal de la superficie (ejes alineados: ±x, ±y, ±z).
    inclinacion (rad) gira la flecha sobre la superficie, alrededor de n.
    Cada tira es una caja en ejes locales: x = largo (hacia la punta),
    y = ancho, z = espesor."""
    p = cruz(n, d)                                   # eje transversal
    if inclinacion:
        ca, sa = math.cos(inclinacion), math.sin(inclinacion)
        d, p = (tuple(ca * d[j] + sa * p[j] for j in range(3)),
                tuple(ca * p[j] - sa * d[j] for j in range(3)))
    rpy = " ".join(f"{v:.4f}" for v in rpy_de_ejes(d, p, n))
    total = largo_cuerpo + FLECHA_PUNTA_ALTO
    a_base = total / 2 - FLECHA_PUNTA_ALTO           # donde empieza la punta
    tiras = [((-total / 2 + a_base) / 2, a_base + total / 2, FLECHA_CUERPO_ANCHO)]
    N = 25                                           # punta = 25 tiras que se afinan
    dl = FLECHA_PUNTA_ALTO / N                       # (la de la base mide 70 mm justos)
    for k in range(N):
        tiras.append((a_base + (k + 0.5) * dl, dl,
                      FLECHA_PUNTA_ANCHO * (1 - k / N)))
    links = []
    for i, (a, largo, ancho) in enumerate(tiras):
        pos = [centro[j] + a * d[j] + FLECHA_ESPESOR / 2 * n[j] for j in range(3)]
        links.append(f"""      <link name="t{i}">
        <pose>{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f} {rpy}</pose>
        <visual name="visual">
          <geometry><box><size>{largo:.4f} {ancho:.4f} {FLECHA_ESPESOR:.4f}</size></box></geometry>
          <material>
            {material(color)}
          </material>
        </visual>
      </link>
""")
    return f"""    <model name="{nombre}">
      <static>true</static>
{''.join(links)}    </model>
"""


def flechas_automaticas(lab, cubos):
    """Para cada cubo: camino más corto inicio->cubo; en cada bifurcación del camino
    (celda con >= 3 salidas) cuelga una flecha del color del cubo, apuntando hacia
    donde sigue el camino, en una pared lateral (paralela al avance) de esa celda.
    El largo = segmentos rectos que siguen antes de la próxima curva (1, 2, 3+)."""
    from collections import deque
    M, tipos = lab["matriz"], lab["tipos"]
    R, C = len(tipos), len(tipos[0])
    compas = [(-1, 0), (0, 1), (1, 0), (0, -1)]             # N, E, S, O (fila, col)
    mundo = [(0, 1), (1, 0), (0, -1), (-1, 0)]              # N, E, S, O (x, y)
    nombre_pared = {0: "N", 1: "E", 2: "S", 3: "O"}

    def salidas(f, c, sin_prohibidas=False):
        """Vecinos abiertos. Para la bifurcación cuentan todas las aberturas que el
        robot ve; para el camino (sin_prohibidas) se evitan las zonas prohibidas."""
        out = []
        for d, (df, dc) in enumerate(compas):
            nf, nc = f + df, c + dc
            if (0 <= nf < R and 0 <= nc < C and M[2 * f + 1 + df][2 * c + 1 + dc] == 0
                    and M[2 * nf + 1][2 * nc + 1] == 0
                    and not (sin_prohibidas and tipos[nf][nc] == T_PROHIBIDA)):
                out.append((d, (nf, nc)))
        return out

    inicio = tuple(lab["inicio"])
    usadas, specs = {}, []
    for spec in cubos:
        color, rc = spec.split(":")
        meta = tuple(int(v) for v in rc.split(","))
        padre, cola = {inicio: None}, deque([inicio])        # BFS
        while cola:
            cur = cola.popleft()
            for _, nb in salidas(*cur, sin_prohibidas=True):
                if nb not in padre:
                    padre[nb] = cur
                    cola.append(nb)
        if meta not in padre:
            print(f"AVISO: el cubo {spec} no es alcanzable desde el inicio.")
            continue
        ruta = []
        n = meta
        while n is not None:
            ruta.append(n)
            n = padre[n]
        ruta.reverse()
        dirs = [compas.index((b[0] - a[0], b[1] - a[1])) for a, b in zip(ruta, ruta[1:])]
        for i, celda in enumerate(ruta[:-1]):
            # en el inicio la entrada también cuenta como salida: si adentro hay 2
            # caminos, el robot ya tiene que elegir
            if len(salidas(*celda)) + (celda == inicio) < 3:
                continue                                      # no es bifurcación
            d = dirs[i]
            j = i
            while j < len(dirs) and dirs[j] == d:             # tramos rectos seguidos
                j += 1
            largo = min(3, j - i)
            # paredes laterales (paralelas al avance): primero las de esta celda,
            # si no hay, las de la celda siguiente del camino. En la misma celda,
            # libres primero y después compartidas (se acomodan en generar()).
            candidatas = [(cel, pared) for cel in (celda, ruta[i + 1])
                          for pared in ((d + 1) % 4, (d + 3) % 4)  # der, izq
                          if M[2 * cel[0] + 1 + compas[pared][0]]
                              [2 * cel[1] + 1 + compas[pared][1]] == 1]
            candidatas = [k for k in candidatas
                          if usadas.get(k, 0) < MAX_FLECHAS_PARED]
            if not candidatas:
                print(f"AVISO: flecha {color} en {celda}: no hay pared cerca; "
                      f"se omite.")
                continue
            (f, c), pared = min(candidatas, key=lambda k: (k[0] != celda,
                                                           usadas.get(k, 0) > 0))
            sig = ruta[i + 1]
            if ((f, c) == sig and i + 1 < len(dirs) and dirs[i + 1] == d
                    and len(salidas(*sig)) + (sig == inicio) >= 3):
                continue      # la siguiente es bifurcación con el mismo sentido: su
                #               propia flecha ya se ve desde acá
            n_in = (-mundo[pared][0], -mundo[pared][1])       # normal hacia la celda
            visto = (-n_in[0], -n_in[1])
            der = (visto[1], -visto[0])
            sentido = "der" if (mundo[d][0] * der[0] + mundo[d][1] * der[1]) > 0 else "izq"
            if f"{color}:{f},{c}:{sentido}:{largo}:{nombre_pared[pared]}" in specs:
                continue                                      # ya está esa misma flecha
            specs.append(f"{color}:{f},{c}:{sentido}:{largo}:{nombre_pared[pared]}")
            usadas[((f, c), pared)] = usadas.get(((f, c), pared), 0) + 1
    return specs


def tramos(flags):
    """Agrupa corridas consecutivas de True -> [(inicio, largo)]."""
    out, i = [], 0
    while i < len(flags):
        if flags[i]:
            j = i
            while j < len(flags) and flags[j]:
                j += 1
            out.append((i, j - i))
            i = j
        else:
            i += 1
    return out


def seccion(titulo, nota=""):
    return (f"\n    <!-- ===================== {titulo} ===================== -->\n"
            + (f"    <!-- {nota} -->\n" if nota else "") + "\n")


def generar(lab, ancho, esp, alto_pared, isla_alto, isla_base, cubos,
            flechas=(), altura_chasis=ALTURA_CHASIS, cubos_en=CUBOS_EN,
            flechas_en=FLECHAS_EN, depositos=(), deposito_lado=DEPOSITO_LADO,
            depositos_en=DEPOSITOS_EN, inclinacion_max=INCLINACION_MAX, semilla=0):
    M, tipos = lab["matriz"], lab["tipos"]
    R, C = len(tipos), len(tipos[0])
    P = ancho + esp                          # paso entre ejes de pared
    cx = lambda c: (c + 0.5) * P             # centro de celda (x)
    cy = lambda r: (R - r - 0.5) * P         # centro de celda (y, fila 0 al norte)
    W, H = C * P + esp, R * P + esp

    def util(r, c):                          # celda existente y no-isla
        return 0 <= r < R and 0 <= c < C and tipos[r][c] != T_ISLA

    # ---- paredes: una caja (un modelo) por cada tramo recto ---------------
    perim, interior = [], []
    for k in range(R + 1):                   # líneas horizontales
        flags = [M[2 * k][2 * c + 1] == 1 and (util(k - 1, c) or util(k, c))
                 for c in range(C)]
        for c0, n in tramos(flags):
            destino = perim if k in (0, R) else interior
            nombre = ("wall_north" if k == 0 else "wall_south") if k in (0, R) \
                else f"wall_h{k}_{c0}"
            if k in (0, R) and len([m for m in perim if nombre in m]):
                nombre += f"_{c0}"
            destino.append(caja_modelo(nombre, (c0 + n / 2) * P, (R - k) * P,
                                       alto_pared / 2, n * P + esp, esp, alto_pared,
                                       COLORES["pared"]))
    for k in range(C + 1):                   # líneas verticales
        flags = [M[2 * r + 1][2 * k] == 1 and (util(r, k - 1) or util(r, k))
                 for r in range(R)]
        for r0, n in tramos(flags):
            destino = perim if k in (0, C) else interior
            nombre = ("wall_west" if k == 0 else "wall_east") if k in (0, C) \
                else f"wall_v{k}_{r0}"
            if k in (0, C) and len([m for m in perim if nombre in m]):
                nombre += f"_{r0}"
            destino.append(caja_modelo(nombre, k * P, (R - r0 - n / 2) * P,
                                       alto_pared / 2, esp, n * P + esp, alto_pared,
                                       COLORES["pared"]))
    n_paredes = len(perim) + len(interior)

    out = [seccion("PERIMETRO", "Paredes exteriores (altura 20 cm, Art. 15)")]
    out += perim
    out.append(seccion("PAREDES INTERNAS",
                       "Un modelo por tramo recto; los pasillos libres miden "
                       f"{ancho} m"))
    out += interior

    # ---- islas -----------------------------------------------------------
    out.append(seccion("ISLAS", f"Bloques grises, base z={isla_base} m, "
                                f"alto {isla_alto} m"))
    for i, isla in enumerate(lab["islas"]):
        h, w, r0, c0 = isla["alto"], isla["ancho"], isla["fila"], isla["col"]
        out.append(caja_modelo(f"island_{i + 1}", (c0 + w / 2) * P,
                               (R - r0 - h / 2) * P, isla_base + isla_alto / 2,
                               w * P + esp, h * P + esp, isla_alto, COLORES["isla"]))
    reg = {(i["fila"] + a, i["col"] + b) for i in lab["islas"]
           for a in range(i["alto"]) for b in range(i["ancho"])}
    for r in range(R):
        for c in range(C):
            if tipos[r][c] == T_ISLA and (r, c) not in reg:
                out.append(caja_modelo(f"solid_{r}_{c}", cx(c), cy(r),
                                       isla_base + isla_alto / 2, P + esp, P + esp,
                                       isla_alto, COLORES["isla"]))

    # ---- marcas en el piso -----------------------------------------------
    out.append(seccion("MARCADORES", "verde = inicio, azul = meta, rojo = zona "
                                     "prohibida (sin colisión)"))
    for r in range(R):
        for c in range(C):
            clave = {T_INICIO: "start_marker", T_META: "goal_marker",
                     T_PROHIBIDA: "forbidden"}.get(tipos[r][c])
            if (clave == "goal_marker" and not MARCAR_META
                    or clave == "start_marker" and not MARCAR_INICIO):
                continue
            if clave:
                col = {"start_marker": "inicio", "goal_marker": "meta",
                       "forbidden": "prohibida"}[clave]
                nom = clave if clave != "forbidden" else f"forbidden_{r}_{c}"
                out.append(caja_modelo(nom, cx(c), cy(r), 0.003, ancho * 0.98,
                                       ancho * 0.98, 0.002, COLORES[col],
                                       colision=False))

    def celda_libre(r, c, que):
        if not (0 <= r < R and 0 <= c < C) or tipos[r][c] in (T_ISLA, T_PROHIBIDA):
            print(f"AVISO: {que} en ({r},{c}) cae fuera del laberinto o en una "
                  f"celda sólida/prohibida; se omite.")
            return False
        return True

    # ---- cubos -----------------------------------------------------------
    if cubos:
        out.append(seccion("CUBOS", "20 mm dinámicos (se pueden agarrar); " +
                           (f"sobre cilindro negro de {altura_chasis} m"
                            if cubos_en == "cilindro" else "apoyados en el piso")))
    for k, spec in enumerate(cubos):
        color, rc = spec.split(":")
        r, c = (int(v) for v in rc.split(","))
        if not celda_libre(r, c, f"cubo {color}"):
            continue
        z = LADO_CUBO / 2
        if cubos_en == "cilindro":
            out.append(cilindro_modelo(f"pedestal_cubo_{color}", cx(c), cy(r),
                                       altura_chasis / 2, PEDESTAL_RADIO,
                                       altura_chasis, COLORES["pedestal"]))
            z = altura_chasis + LADO_CUBO / 2
        out.append(caja_modelo(f"cube_{color}", cx(c), cy(r), z, LADO_CUBO,
                               LADO_CUBO, LADO_CUBO, COLORES[color],
                               estatico=False, masa=0.01))

    # ---- depósitos ---------------------------------------------------------
    if depositos:
        out.append(seccion("DEPOSITOS", f"bandeja de {deposito_lado} m; rojo = 1, "
                                        "verde = 2, azul = 3"))
    # afuera: fila paralela a la pared de la entrada; "frente" apunta hacia afuera
    ir, ic = lab["inicio"]
    if ir == R - 1:
        boca, frente = (cx(ic), 0.0), (0, -1)
    elif ir == 0:
        boca, frente = (cx(ic), R * P), (0, 1)
    elif ic == 0:
        boca, frente = (0.0, cy(ir)), (-1, 0)
    else:
        boca, frente = (C * P, cy(ir)), (1, 0)
    derecha = (-frente[1], frente[0])        # mirando la entrada desde afuera
    afuera = [sp for sp in depositos if sp.split(":")[1].lower() == "afuera"]
    for spec in depositos:
        color, rc = spec.split(":")
        if rc.lower() == "afuera":
            k = afuera.index(spec) - (len(afuera) - 1) / 2       # -1, 0, 1
            dist = esp / 2 + DEPOSITO_DIST
            x = boca[0] + frente[0] * dist + derecha[0] * k * DEPOSITO_SEP
            y = boca[1] + frente[1] * dist + derecha[1] * k * DEPOSITO_SEP
        else:
            r, c = (int(v) for v in rc.split(","))
            if not celda_libre(r, c, f"depósito {color}"):
                continue
            x, y = cx(c), cy(r)
        nombre = f"deposito_{NUM_DEPOSITO.get(color, 0)}_{color}"
        z = DEPOSITO_ESPESOR / 2
        if depositos_en == "cilindro":
            alto = altura_chasis - DEPOSITO_ESPESOR
            out.append(cilindro_modelo(f"pedestal_{nombre}", x, y, alto / 2,
                                       PEDESTAL_RADIO, alto, COLORES["pedestal"]))
            z = altura_chasis - DEPOSITO_ESPESOR / 2
        out.append(caja_modelo(nombre, x, y, z, deposito_lado, deposito_lado,
                               DEPOSITO_ESPESOR, COLORES[color]))

    # ---- flechas ---------------------------------------------------------
    azar = random.Random(semilla)            # inclinaciones reproducibles
    if flechas:
        out.append(seccion("FLECHAS", f"medidas del reglamento; montaje: {flechas_en}"
                                      f", altura {altura_chasis} m"))
    vec = {"arriba": (0, 1, 0), "abajo": (0, -1, 0), "izq": (-1, 0, 0),
           "der": (1, 0, 0)}
    normal_pared = {"N": (0, -1, 0), "S": (0, 1, 0), "E": (-1, 0, 0), "O": (1, 0, 0)}
    ocupacion_piso = {}
    por_pared, ocupacion_pared = {}, {}        # flechas que comparten pared
    for spec in flechas:
        campos = spec.split(":")
        if len(campos) > 4:
            clave = (campos[1], campos[4].upper())
            por_pared[clave] = por_pared.get(clave, 0) + 1
    for k, spec in enumerate(flechas):
        campos = spec.split(":")
        color, rc, sentido, largo = campos[:4]
        r, c = (int(v) for v in rc.split(","))
        L = FLECHA_CUERPO_LARGO[int(largo)]
        if not celda_libre(r, c, f"flecha {color}"):
            continue
        nombre = f"arrow_{color}_{r}_{c}_{k}"
        usa_pared = flechas_en == "pared" and not (
            len(campos) > 4 and campos[4].upper() == "PISO")
        if usa_pared:
            pared = campos[4].upper() if len(campos) > 4 else None
            if pared not in normal_pared:
                print(f"AVISO: flecha {spec}: con --flechas-en pared hay que "
                      f"indicar la pared (N/E/S/O); se omite.")
                continue
            idx = {"N": (2 * r, 2 * c + 1), "S": (2 * r + 2, 2 * c + 1),
                   "E": (2 * r + 1, 2 * c + 2), "O": (2 * r + 1, 2 * c)}[pared]
            if M[idx[0]][idx[1]] != 1:
                print(f"AVISO: flecha {spec}: no hay pared {pared} en esa celda; "
                      f"se omite.")
                continue
            n = normal_pared[pared]
            base = {"N": (cx(c), (R - r) * P, 0), "S": (cx(c), (R - r - 1) * P, 0),
                    "E": ((c + 1) * P, cy(r), 0), "O": (c * P, cy(r), 0)}[pared]
            centro = (base[0] + n[0] * esp / 2, base[1] + n[1] * esp / 2,
                      altura_chasis)
            visto = (-n[0], -n[1], 0)                 # mirada del robot hacia la pared
            der = (visto[1], -visto[0], 0)
            d = {"der": der, "izq": tuple(-v for v in der),
                 "arriba": (0, 0, 1), "abajo": (0, 0, -1)}[sentido]
            # varias en la misma pared: de a 2 lado a lado, filas hacia arriba
            clave = (rc, pared)
            i_p = ocupacion_pared.get(clave, 0)
            ocupacion_pared[clave] = i_p + 1
            fila_p, n_tot = divmod(i_p, 2)[0], por_pared[clave]
            en_fila = min(2, n_tot - 2 * fila_p)
            dh = 0.0 if en_fila == 1 else (-1, 1)[i_p % 2] * FLECHA_SEP_H
            centro = (centro[0] + dh * der[0], centro[1] + dh * der[1],
                      centro[2] + fila_p * FLECHA_SEP_V)
        else:
            n, d = (0, 0, 1), vec[sentido]
            k_piso = ocupacion_piso.get((r, c), 0)
            ocupacion_piso[(r, c)] = k_piso + 1
            desv = (0.0, 0.09, -0.09, 0.0)[k_piso % 4]  # varias flechas en la celda:
            p_ = cruz(n, d)                             # se corren al costado
            centro = (cx(c) + desv * p_[0], cy(r) + desv * p_[1], 0.0045)
        incl = math.radians(azar.uniform(-inclinacion_max, inclinacion_max))
        out.append(flecha_modelo(nombre, centro, d, n, L, COLORES[color], incl))

    # ---- piso gris sobre el plano ----------------------------------------
    piso = caja_modelo("maze_floor", C * P / 2, R * P / 2, 0.001, W, H, 0.002, COLORES["piso"], colision=False)
    ir, ic = lab["inicio"]
    info = {"paredes": n_paredes, "islas": len(lab["islas"]),
            "spawn": (round(cx(ic), 3), round(cy(ir), 3)),
            "tam_m": (round(W, 2), round(H, 2)), "centro": (W / 2, H / 2)}
    return piso, "".join(out), info


MUNDO = """<?xml version="1.0" ?>
<!-- Generado por caid_04_a_world.py. Laberinto {R}x{C} celdas, pasillo {ancho} m.
     Spawn del robot sugerido: x={sx} y={sy} yaw=1.5708 (mirando al norte). -->
<sdf version="1.9">
  <world name="{nombre}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.81</gravity>
    <light type="directional" name="sol">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -1</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <pose>{gx} {gy} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{G} {G}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{G} {G}</size></plane></geometry>
          <material>
            <ambient>0.82 0.82 0.82 1</ambient>
            <diffuse>0.82 0.82 0.82 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
{piso}
{modelos}
  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--entrada", default=ENTRADA)
    ap.add_argument("--salida", default=SALIDA)
    ap.add_argument("--ancho", type=float, default=ANCHO_LIBRE)
    ap.add_argument("--espesor", type=float, default=ESPESOR)
    ap.add_argument("--alto-pared", type=float, default=ALTO_PARED)
    ap.add_argument("--isla-alto", type=float, default=ISLA_ALTO)
    ap.add_argument("--isla-base", type=float, default=ISLA_BASE)
    ap.add_argument("--cubos", nargs="*", default=[], help="color:fila,col")
    ap.add_argument("--flechas", nargs="*", default=[],
                    help="color:fila,col:sentido:largo[:pared]")
    ap.add_argument("--altura-chasis", type=float, default=ALTURA_CHASIS,
                    help="altura del cilindro (m). VALOR SUPUESTO, ver cabecera")
    ap.add_argument("--cubos-en", choices=["cilindro", "piso"], default=CUBOS_EN)
    ap.add_argument("--flechas-en", choices=["pared", "piso"], default=FLECHAS_EN)
    ap.add_argument("--flechas-auto", action="store_true",
                    help="genera las flechas en las bifurcaciones hacia cada cubo")
    ap.add_argument("--depositos", nargs="*", default=[], help="color:fila,col o color:afuera")
    ap.add_argument("--deposito-lado", type=float, default=DEPOSITO_LADO,
                    help="lado de la bandeja (m). VALOR SUPUESTO, ver cabecera")
    ap.add_argument("--depositos-en", choices=["cilindro", "piso"],
                    default=DEPOSITOS_EN)
    ap.add_argument("--inclinacion-max", type=float, default=INCLINACION_MAX,
                    help="grados, giro al azar de cada flecha (reglamento: <= 30)")
    ap.add_argument("--semilla", type=int, default=0,
                    help="semilla de las inclinaciones")
    a = ap.parse_args()
    if not 0 <= a.inclinacion_max <= 30:
        raise SystemExit("--inclinacion-max debe estar entre 0 y 30 grados")

    with open(a.entrada) as fh:
        lab = json.load(fh)
    if not a.cubos and "cubos" in lab:       # posiciones elegidas por el generador
        a.cubos = [f"{col}:{f},{c}" for col, (f, c) in lab["cubos"].items()]
    if not MARCAR_PROHIBIDAS:                # sin marca no hay zona prohibida
        lab["tipos"] = [[0 if t == T_PROHIBIDA else t for t in fila]
                        for fila in lab["tipos"]]
    if PONER_DEPOSITOS and not a.depositos and DEPOSITOS_AFUERA:
        a.depositos = [f"{col}:afuera" for col in NUM_DEPOSITO]
    elif PONER_DEPOSITOS and not a.depositos and "depositos" in lab:
        a.depositos = [f"{col}:{f},{c}" for col, (f, c) in lab["depositos"].items()]
    if ABRIR_INICIO:                         # entrada: sacar la pared exterior
        M, (r, c) = lab["matriz"], lab["inicio"]
        R, C = len(lab["tipos"]), len(lab["tipos"][0])
        borde = ((2 * R, 2 * c + 1) if r == R - 1 else (0, 2 * c + 1) if r == 0
                 else (2 * r + 1, 0) if c == 0 else (2 * r + 1, 2 * C)
                 if c == C - 1 else None)
        if borde:
            M[borde[0]][borde[1]] = 0
        else:
            print("AVISO: el inicio no está en el borde; no se abre el perímetro.")
    if a.flechas_auto:
        if a.flechas_en != "pared":
            raise SystemExit("--flechas-auto necesita --flechas-en pared")
        auto_specs = flechas_automaticas(lab, a.cubos)
        print(f"Flechas automáticas ({len(auto_specs)}):", *auto_specs, sep="\n  ")
        a.flechas = list(a.flechas) + auto_specs
    piso, cuerpo, info = generar(lab, a.ancho, a.espesor, a.alto_pared,
                                 a.isla_alto, a.isla_base, a.cubos, a.flechas,
                                 a.altura_chasis, a.cubos_en, a.flechas_en,
                                 a.depositos, a.deposito_lado, a.depositos_en,
                                 a.inclinacion_max, a.semilla)
    R, C = len(lab["tipos"]), len(lab["tipos"][0])
    # nombre del mundo = nombre del archivo (cada laberinto se distingue en Gazebo)
    nombre = re.sub(r"[^A-Za-z0-9_]", "_", os.path.splitext(os.path.basename(a.salida))[0])
    xml = MUNDO.format(nombre=nombre, R=R, C=C, ancho=a.ancho, sx=info["spawn"][0],
                       sy=info["spawn"][1],
                       gx=round(info["centro"][0], 3), gy=round(info["centro"][1], 3),
                       piso=piso, G=round(max(info["tam_m"]) + 2, 1),
                       modelos=cuerpo)
    with open(a.salida, "w", encoding="utf-8") as fh:
        fh.write(xml)
    print(f"{a.salida}: {info['paredes']} tramos de pared, {info['islas']} islas, "
          f"{info['tam_m'][0]} x {info['tam_m'][1]} m")
    print(f"Spawn del robot: x={info['spawn'][0]} y={info['spawn'][1]} yaw=1.5708")
    print(f"Abrir con:  gz sim -r {a.salida}")


if __name__ == "__main__":
    main()
