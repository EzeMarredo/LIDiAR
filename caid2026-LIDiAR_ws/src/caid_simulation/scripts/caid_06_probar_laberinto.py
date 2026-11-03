#!/usr/bin/env python3
"""
CAID 2026 - CÓDIGO 6: Probador de laberintos (.world de Gazebo)
================================================================
Lee un .world ya generado, reconstruye el laberinto a partir de los modelos
(paredes, islas, marcas, cubos, depósitos y flechas) y verifica las pautas del
proyecto. No usa el JSON: prueba exactamente lo que va a cargar Gazebo.

Qué controla
  Dimensiones   campo <= 4 x 6 m, pasillo libre 0.32 m, paredes de 0.20 m, todo
                alineado a la grilla.
  Perímetro     cerrado salvo UNA entrada, en la celda de inicio.
  Islas         hay islas y cada una está rodeada por un bucle de pasillo. En el
                grafo de paredes (postes = nodos), el contorno de la isla no toca
                el perímetro.
  Complejidad   bucles independientes (número ciclomático E - V + 1),
                bifurcaciones y callejones. Rutas alternativas: tramos del camino a
                cada cubo que no son puentes (si se cortan, hay otra forma de
                llegar).
  Cubos         rojo, verde y azul de 20 mm, dinámicos, apoyados sobre su cilindro
                negro.
  Depósitos     1 = rojo, 2 = verde, 3 = azul. Adentro (en una celda) o afuera
                junto a la entrada, sin tapar la salida. Bandeja donde el cubo entra entero
                (lado >= 20 mm x raíz de 2, en cualquier giro), a la misma altura
                que los cubos y alcanzable desde el cubo.
  Flechas       punta 70x50 mm, cuerpo 10 mm, L = 30/60/100 mm (±1 mm), en la
                pared, inclinación <= 30°.
  Señalización  simula un robot que sale del inicio y, en cada bifurcación, sigue
                la flecha del color de su cubo (en su celda o en la de al lado).
                Debe llegar al cubo sin pisar zonas prohibidas. Además controla
                que el largo de cada flecha coincida con los tramos rectos que
                siguen (1 / 2 / 3 o más).

Uso:
    python3 caid_06_probar_laberinto.py caid_laberinto_2.world
    python3 caid_06_probar_laberinto.py *.world --detalle
Sale con código 1 si alguna prueba FALLA (sirve para scripts / CI).
"""
import argparse
import math
import re
import sys
import xml.etree.ElementTree as ET
from collections import deque

# =====================================================================
# PAUTAS (tolerancias en m)
# =====================================================================
CAMPO_MAX = (4.0, 6.0)
PASILLO = 0.32
ALTO_PARED = 0.20
TOL = 0.002
LADO_CUBO = 0.020
FLECHA = {"punta_ancho": 0.070, "punta_alto": 0.050, "cuerpo_ancho": 0.010}
FLECHA_L = {1: 0.030, 2: 0.060, 3: 0.100}
TOL_FLECHA = 0.001
INCLINACION_MAX = 30.0          # grados
DEPOSITOS = {"rojo": 1, "verde": 2, "azul": 3}
DEP_MAX_ENTRADA = 1.0           # m, depósito de afuera: lejos como máximo de la entrada
DEP_LIBRE_ENTRADA = 0.25        # m, espacio libre mínimo frente a la entrada
MIN_BUCLES = 3                  # bucles independientes mínimos
MIN_BIF_CAMINO = 2              # bifurcaciones mínimas en cada camino inicio -> cubo
COMPAS = [(-1, 0), (0, 1), (1, 0), (0, -1)]     # N, E, S, O (dfila, dcol)
NOMBRE_DIR = "NESO"


# =====================================================================
# LECTURA DEL .world
# =====================================================================
def floats(txt, n=6):
    v = [float(x) for x in (txt or "").split()]
    return v + [0.0] * (n - len(v))


def rot(roll, pitch, yaw):
    """Matriz de rotación SDF (Rz(yaw) Ry(pitch) Rx(roll)), filas."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def leer_world(ruta):
    texto = open(ruta, encoding="utf-8").read()
    m = re.search(r"Laberinto (\d+)x(\d+) celdas", texto)
    if not m:
        raise SystemExit(f"{ruta}: no es un .world de caid_04_a_world.py")
    R, C = int(m.group(1)), int(m.group(2))
    modelos = {}
    for mod in ET.fromstring(texto).iter("model"):
        base = floats(mod.findtext("pose"))
        piezas = []
        for link in mod.findall("link"):
            lp = floats(link.findtext("pose"))
            geo = link.find("visual/geometry")
            pieza = {"pos": [base[i] + lp[i] for i in range(3)],
                     "R": rot(*[base[i] + lp[i] for i in range(3, 6)])}
            if geo.find("box") is not None:
                pieza["size"] = floats(geo.findtext("box/size"), 3)
            elif geo.find("cylinder") is not None:
                pieza["radio"] = float(geo.findtext("cylinder/radius"))
                pieza["largo"] = float(geo.findtext("cylinder/length"))
            pieza["color"] = floats(link.findtext("visual/material/diffuse"), 4)[:3]
            piezas.append(pieza)
        modelos[mod.get("name")] = {"static": mod.findtext("static") == "true",
                                    "piezas": piezas}
    return R, C, modelos


class Mundo:
    """Laberinto reconstruido: paredes por celda, islas, marcas y objetos."""

    def __init__(self, ruta):
        self.R, self.C, self.mod = leer_world(ruta)
        R, C = self.R, self.C
        oeste = self.mod["wall_west"]["piezas"][0]
        este = next(v for k, v in self.mod.items() if k.startswith("wall_east"))
        self.esp = oeste["size"][0]
        self.P = este["piezas"][0]["pos"][0] / C
        P = self.P
        self.cx = lambda c: (c + 0.5) * P
        self.cy = lambda r: (R - r - 0.5) * P
        # paredes: H[k][c] línea horizontal k (0 = norte), V[r][k] línea vertical k
        self.H = [[0] * C for _ in range(R + 1)]
        self.V = [[0] * (C + 1) for _ in range(R)]
        self.desalineadas, self.altos = [], []
        for nombre, m in self.mod.items():
            if not nombre.startswith("wall"):
                continue
            pz = m["piezas"][0]
            (x, y, _), (sx, sy, sz) = pz["pos"], pz["size"]
            self.altos.append(sz)
            if sx > sy:                                   # horizontal
                k = R - y / P
                ok = abs(k - round(k)) * P < TOL and abs(sy - self.esp) < TOL
                for c in range(C):
                    if x - sx / 2 < self.cx(c) < x + sx / 2:
                        self.H[round(k)][c] = 1
            else:
                k = x / P
                ok = abs(k - round(k)) * P < TOL and abs(sx - self.esp) < TOL
                for r in range(R):
                    if y - sy / 2 < self.cy(r) < y + sy / 2:
                        self.V[r][round(k)] = 1
            if not ok:
                self.desalineadas.append(nombre)
        # islas = celdas sólidas
        self.isla = [[False] * C for _ in range(R)]
        self.islas = []
        for nombre, m in self.mod.items():
            if nombre.startswith(("island", "solid")):
                pz = m["piezas"][0]
                (x, y, _), (sx, sy, _) = pz["pos"], pz["size"]
                celdas = [(r, c) for r in range(R) for c in range(C)
                          if abs(self.cx(c) - x) < sx / 2 and abs(self.cy(r) - y) < sy / 2]
                for r, c in celdas:
                    self.isla[r][c] = True
                self.islas.append((nombre, celdas))
        # inicio: la baldosa verde si existe; si no, la celda de la única entrada
        if "start_marker" in self.mod:
            self.inicio = self.celda_de(self.mod["start_marker"]["piezas"][0]["pos"])
        else:
            huecos = self.aberturas()
            self.inicio = huecos[0][1] if len(huecos) == 1 else None
        self.prohibidas = {self.celda_de(m["piezas"][0]["pos"])
                           for k, m in self.mod.items() if k.startswith("forbidden")}

    def aberturas(self):
        """Huecos del perímetro: [(lado, celda)]."""
        R, C = self.R, self.C
        return ([("N", (0, c)) for c in range(C) if not self.H[0][c]]
                + [("S", (R - 1, c)) for c in range(C) if not self.H[R][c]]
                + [("O", (r, 0)) for r in range(R) if not self.V[r][0]]
                + [("E", (r, C - 1)) for r in range(R) if not self.V[r][C]])

    def boca(self):
        """Centro de la entrada (x, y) o None."""
        h = self.aberturas()
        if len(h) != 1:
            return None
        lado, (r, c) = h[0]
        P = self.P
        return {"N": (self.cx(c), self.R * P), "S": (self.cx(c), 0.0),
                "O": (0.0, self.cy(r)), "E": (self.C * P, self.cy(r))}[lado]

    def celda_de(self, pos):
        return (self.R - 1 - int(pos[1] // self.P), int(pos[0] // self.P))

    def hay_pared(self, r, c, d):
        return bool((self.H[r][c], self.V[r][c + 1], self.H[r + 1][c], self.V[r][c])[d])

    def libre(self, r, c):
        return 0 <= r < self.R and 0 <= c < self.C and not self.isla[r][c]

    def vecinos(self, r, c, evitar=()):
        for d, (dr, dc) in enumerate(COMPAS):
            nb = (r + dr, c + dc)
            if self.libre(*nb) and not self.hay_pared(r, c, d) and nb not in evitar:
                yield d, nb

    def grado(self, cel):
        return sum(1 for _ in self.vecinos(*cel))

    def libres(self):
        return [(r, c) for r in range(self.R) for c in range(self.C) if self.libre(r, c)]

    def bfs(self, origen, evitar=()):
        padre, cola = {origen: None}, deque([origen])
        while cola:
            cur = cola.popleft()
            for _, nb in self.vecinos(*cur, evitar):
                if nb not in padre:
                    padre[nb] = cur
                    cola.append(nb)
        return padre

    def ruta(self, a, b, evitar=()):
        padre = self.bfs(a, evitar)
        if b not in padre:
            return None
        out = [b]
        while padre[out[-1]] is not None:
            out.append(padre[out[-1]])
        return out[::-1]


# =====================================================================
# PRUEBAS
# =====================================================================
class Reporte:
    def __init__(self, detalle):
        self.filas, self.fallas, self.detalle = [], 0, detalle

    def __call__(self, estado, prueba, texto, extra=()):
        self.filas.append((estado, prueba, texto, list(extra)))
        self.fallas += estado == "FALLA"

    def imprimir(self):
        for estado, prueba, texto, extra in self.filas:
            print(f"  [{estado:5s}] {prueba:14s} {texto}")
            for e in extra if (self.detalle or estado != "OK") else []:
                print(f"            - {e}")


def probar_dimensiones(w, rep):
    ancho, largo = w.C * w.P + w.esp, w.R * w.P + w.esp
    rep("OK" if ancho <= CAMPO_MAX[0] and largo <= CAMPO_MAX[1] else "FALLA",
        "campo", f"{ancho:.2f} x {largo:.2f} m (máx {CAMPO_MAX[0]} x {CAMPO_MAX[1]})")
    libre = w.P - w.esp
    rep("OK" if abs(libre - PASILLO) <= TOL else "FALLA", "pasillo",
        f"ancho libre {libre * 1000:.1f} mm (pauta {PASILLO * 1000:.0f} mm)")
    malos = [a for a in w.altos if abs(a - ALTO_PARED) > TOL]
    rep("OK" if not malos else "FALLA", "paredes",
        f"{len(w.altos)} tramos de {ALTO_PARED * 100:.0f} cm"
        + (f", {len(malos)} con otra altura" if malos else ""))
    rep("OK" if not w.desalineadas else "FALLA", "grilla",
        "todas las paredes sobre la grilla" if not w.desalineadas
        else f"{len(w.desalineadas)} fuera de grilla", w.desalineadas)


def probar_perimetro(w, rep):
    huecos = w.aberturas()
    ok = len(huecos) == 1 and huecos[0][1] == w.inicio
    rep("OK" if ok else "FALLA", "perímetro",
        f"{len(huecos)} abertura(s): " + ", ".join(f"{l} en {c}" for l, c in huecos)
        + f"; inicio en {w.inicio}")


def probar_islas(w, rep):
    if not w.islas:
        rep("FALLA", "islas", "el laberinto no tiene islas")
        return
    R, C = w.R, w.C

    def paredes_poste(pr, pc):      # poste (pr, pc) en coordenadas de esquina
        out = []
        if pc < C and (w.H[pr][pc] or celda_isla(pr - 1, pc) or celda_isla(pr, pc)):
            out.append((pr, pc + 1))
        if pc > 0 and (w.H[pr][pc - 1] or celda_isla(pr - 1, pc - 1) or celda_isla(pr, pc - 1)):
            out.append((pr, pc - 1))
        if pr < R and (w.V[pr][pc] or celda_isla(pr, pc - 1) or celda_isla(pr, pc)):
            out.append((pr + 1, pc))
        if pr > 0 and (w.V[pr - 1][pc] or celda_isla(pr - 1, pc - 1) or celda_isla(pr - 1, pc)):
            out.append((pr - 1, pc))
        return out

    def celda_isla(r, c):
        return 0 <= r < R and 0 <= c < C and w.isla[r][c]

    pegadas = []
    for nombre, celdas in w.islas:
        postes = {(r + a, c + b) for r, c in celdas for a in (0, 1) for b in (0, 1)}
        vist, cola, toca = set(postes), deque(postes), False
        while cola and not toca:
            pr, pc = cola.popleft()
            toca = pr in (0, R) or pc in (0, C)
            for q in paredes_poste(pr, pc):
                if q not in vist:
                    vist.add(q)
                    cola.append(q)
        if toca:
            pegadas.append(f"{nombre} {celdas[0]}: unida al perímetro por paredes, "
                           "no hay bucle que la rodee")
    tam = ", ".join(f"{n}={len(c)} celda(s)" for n, c in w.islas)
    rep("OK" if not pegadas else "FALLA", "islas",
        f"{len(w.islas)} islas, {len(w.islas) - len(pegadas)} rodeadas por un bucle",
        pegadas or [tam])


def puentes_en_ruta(w, ruta, evitar):
    """Tramos de la ruta que son puentes (si se cortan, se pierde el objetivo)."""
    puentes = 0
    for a, b in zip(ruta, ruta[1:]):
        padre, cola = {a: None}, deque([a])
        while cola:
            cur = cola.popleft()
            for _, nb in w.vecinos(*cur, evitar):
                if {cur, nb} == {a, b} or nb in padre:
                    continue
                padre[nb] = cur
                cola.append(nb)
        puentes += b not in padre
    return puentes


def probar_complejidad(w, rep):
    libres = w.libres()
    aristas = sum(w.grado(c) for c in libres) // 2
    bucles = aristas - len(libres) + 1
    grados = [w.grado(c) for c in libres]
    texto = (f"{len(libres)} celdas, {aristas} pasillos, {bucles} bucles, "
             f"{sum(g >= 3 for g in grados)} bifurcaciones "
             f"({sum(g == 4 for g in grados)} cruces), {sum(g == 1 for g in grados)} "
             "callejones")
    rep("OK" if bucles >= max(MIN_BUCLES, len(w.islas)) else "FALLA", "complejidad",
        texto)
    alcanzables = w.bfs(w.inicio, w.prohibidas)
    sueltas = [c for c in libres if c not in alcanzables and c not in w.prohibidas]
    rep("OK" if not sueltas else "AVISO", "conectividad",
        f"{len(libres) - len(w.prohibidas) - len(sueltas)} celdas alcanzables sin "
        f"pisar zonas prohibidas" + (f", {len(sueltas)} aisladas" if sueltas else ""),
        [str(s) for s in sueltas])


def probar_objetos(w, rep):
    """Cubos sobre su cilindro y depósitos. Devuelve {color: (cubo, depósito)}."""
    out = {}
    hay_depositos = any(k.startswith("deposito_") for k in w.mod)
    if not hay_depositos:
        rep("AVISO", "depósitos", "el mundo no tiene depósitos (no se controlan)")
    for color, num in DEPOSITOS.items():
        cubo = w.mod.get(f"cube_{color}")
        if not cubo:
            rep("FALLA", f"cubo {color}", "no está")
            continue
        pz = cubo["piezas"][0]
        cel = w.celda_de(pz["pos"])
        lado_ok = all(abs(s - LADO_CUBO) <= TOL_FLECHA for s in pz["size"])
        base = pz["pos"][2] - pz["size"][2] / 2
        ped = w.mod.get(f"pedestal_cubo_{color}")
        tope = None
        if ped:
            pp = ped["piezas"][0]
            tope = pp["pos"][2] + pp["largo"] / 2
        problemas = []
        if not lado_ok:
            problemas.append(f"lado {pz['size']} (pauta 20 mm)")
        if cubo["static"]:
            problemas.append("es estático, no se puede agarrar")
        if tope is None:
            problemas.append("no tiene cilindro negro")
        elif abs(tope - base) > TOL_FLECHA:
            problemas.append(f"no apoya en el cilindro (tope {tope:.3f}, base {base:.3f})")
        if not w.libre(*cel) or cel in w.prohibidas:
            problemas.append(f"está en una celda sólida o prohibida {cel}")
        rep("OK" if not problemas else "FALLA", f"cubo {color}",
            f"en {cel}, 20 mm, sobre cilindro a {base:.3f} m", problemas)

        nombre = f"deposito_{num}_{color}"
        dep = w.mod.get(nombre)
        if not dep:
            if not hay_depositos:
                out[color] = (cel, None)
                continue
            rep("FALLA", f"depósito {num}", f"falta {nombre} (para el cubo {color})")
            out[color] = (cel, None)
            continue
        dz = dep["piezas"][0]
        dcel = w.celda_de(dz["pos"])
        lado = min(dz["size"][:2])
        x, y = dz["pos"][:2]
        if not (0 <= dcel[0] < w.R and 0 <= dcel[1] < w.C):
            out[color] = (cel, "afuera")
            problemas = []
            m = lado / 2 + w.esp / 2
            if -m < x < w.C * w.P + m and -m < y < w.R * w.P + m:
                problemas.append("pisa la pared del perímetro")
            boca = w.boca()
            if boca:
                dist = math.hypot(x - boca[0], y - boca[1])
                if dist > DEP_MAX_ENTRADA:
                    problemas.append(f"a {dist:.2f} m de la entrada (máx {DEP_MAX_ENTRADA})")
                if dist - lado * 0.71 < DEP_LIBRE_ENTRADA:
                    problemas.append("tapa la salida del laberinto")
            else:
                dist = float("nan")
            if lado < LADO_CUBO * math.sqrt(2):
                problemas.append(f"lado {lado * 1000:.0f} mm: el cubo no entra entero girado")
            cara_sup = dz["pos"][2] + dz["size"][2] / 2
            if abs(cara_sup - base) > 0.005:
                problemas.append(f"cara superior a {cara_sup:.3f} m y el cubo está a "
                                 f"{base:.3f} m")
            rep("OK" if not problemas else "FALLA", f"depósito {num}",
                f"{color}, afuera a {dist:.2f} m de la entrada ({x:.2f}, {y:.2f}), "
                f"bandeja de {lado * 1000:.0f} mm a {cara_sup:.3f} m", problemas)
            continue
        cara = dz["pos"][2] + dz["size"][2] / 2
        problemas = []
        if lado < LADO_CUBO * math.sqrt(2):
            problemas.append(f"lado {lado * 1000:.0f} mm: el cubo no entra entero girado")
        if abs(cara - base) > 0.005:
            problemas.append(f"cara superior a {cara:.3f} m y el cubo está a {base:.3f} m")
        if not w.libre(*dcel) or dcel in w.prohibidas:
            problemas.append(f"está en una celda sólida o prohibida {dcel}")
        if w.ruta(cel, dcel, w.prohibidas) is None:
            problemas.append("no se llega desde el cubo sin pisar zonas prohibidas")
        rep("OK" if not problemas else "FALLA", f"depósito {num}",
            f"{color}, en {dcel}, bandeja de {lado * 1000:.0f} mm a {cara:.3f} m",
            problemas)
        out[color] = (cel, dcel)
    return out


def medir_flecha(w, nombre, piezas):
    """Medidas y ubicación de una flecha hecha de tiras (t0 = cuerpo, resto = punta)."""
    def ejes(pz):
        return [[pz["R"][i][j] for i in range(3)] for j in range(3)]   # columnas

    cuerpo, punta = piezas[0], piezas[1:]
    tip = [sum(p["pos"][i] for p in punta) / len(punta) for i in range(3)]
    d = [tip[i] - cuerpo["pos"][i] for i in range(3)]
    nd = math.sqrt(sum(v * v for v in d))
    d = [v / nd for v in d]

    def extension(pz, v):
        return sum(abs(sum(e[i] * v[i] for i in range(3))) * s
                   for e, s in zip(ejes(pz), pz["size"]))

    # la dirección estimada se ajusta al eje propio del cuerpo (evita el error de
    # redondeo de las posiciones, que se multiplica por el ancho de la punta)
    e0 = ejes(cuerpo)
    i_n = min(range(3), key=lambda i: cuerpo["size"][i])            # espesor
    n = e0[i_n]
    i_d = max((i for i in range(3) if i != i_n),
              key=lambda i: abs(sum(e0[i][k] * d[k] for k in range(3))))
    s = 1 if sum(e0[i_d][k] * d[k] for k in range(3)) > 0 else -1
    d = [s * v for v in e0[i_d]]
    p = [n[1] * d[2] - n[2] * d[1], n[2] * d[0] - n[0] * d[2], n[0] * d[1] - n[1] * d[0]]
    med = {"L": extension(cuerpo, d), "cuerpo_ancho": extension(cuerpo, p),
           "punta_alto": sum(extension(t, d) for t in punta),
           "punta_ancho": max(extension(t, p) for t in punta)}
    zs = [pz["pos"][2] + s * extension(pz, [0, 0, 1]) / 2 for pz in piezas for s in (-1, 1)]
    xs = [pz["pos"][0] for pz in piezas]
    ys = [pz["pos"][1] for pz in piezas]
    centro = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    vertical = abs(d[2]) > 0.75
    incl = math.degrees(math.acos(min(1, abs(d[2])))) if vertical else \
        math.degrees(math.asin(min(1, abs(d[2]))))
    direccion = None if vertical else (
        (1 if d[0] > 0 else 3) if abs(d[0]) > abs(d[1]) else (0 if d[1] > 0 else 2))
    # pared: la normal debe ser horizontal y la flecha pegada a la cara del muro
    pared, problemas = None, []
    r, c = w.celda_de((centro[0], centro[1]))
    if abs(n[2]) > 0.1:
        problemas.append("no está en una pared (está acostada)")
    else:
        if abs(n[0]) > abs(n[1]):
            lado = 3 if centro[0] - c * w.P < w.P / 2 else 1
            cara = c * w.P + w.esp / 2 if lado == 3 else (c + 1) * w.P - w.esp / 2
            dist = abs(cuerpo["pos"][0] - cara)
        else:
            lado = 0 if centro[1] - (w.R - 1 - r) * w.P > w.P / 2 else 2
            cara = (w.R - r) * w.P - w.esp / 2 if lado == 0 else (w.R - r - 1) * w.P + w.esp / 2
            dist = abs(cuerpo["pos"][1] - cara)
        pared = NOMBRE_DIR[lado]
        if dist > 0.004 or not w.libre(r, c) or not w.hay_pared(r, c, lado):
            problemas.append(f"no apoya en una pared ({pared} de {(r, c)})")
    if min(zs) < 0 or max(zs) > ALTO_PARED:
        problemas.append(f"se sale de la pared en altura ({min(zs):.3f}-{max(zs):.3f} m)")
    for k, v in FLECHA.items():
        if abs(med[k] - v) > TOL_FLECHA:
            problemas.append(f"{k} = {med[k] * 1000:.1f} mm (pauta {v * 1000:.0f})")
    L = min(FLECHA_L, key=lambda k: abs(FLECHA_L[k] - med["L"]))
    if abs(FLECHA_L[L] - med["L"]) > TOL_FLECHA:
        problemas.append(f"L = {med['L'] * 1000:.1f} mm (pauta 30/60/100)")
    if incl > INCLINACION_MAX + 0.5:
        problemas.append(f"inclinación {incl:.1f}° (máx {INCLINACION_MAX:.0f}°)")
    color = nombre.split("_")[1]
    return {"nombre": nombre, "color": color, "celda": (r, c), "dir": direccion,
            "largo": L, "incl": incl, "pared": pared, "problemas": problemas,
            "med": med}


def probar_flechas(w, rep):
    flechas = [medir_flecha(w, k, m["piezas"]) for k, m in w.mod.items()
               if k.startswith("arrow_")]
    malas = [f"{f['nombre']}: " + "; ".join(f["problemas"]) for f in flechas
             if f["problemas"]]
    if not flechas:
        rep("FALLA", "flechas", "no hay flechas")
        return []
    incl = max(f["incl"] for f in flechas)
    rep("OK" if not malas else "FALLA", "flechas",
        f"{len(flechas)} flechas en pared; punta 70x50, cuerpo 10 mm, "
        f"L 30/60/100 (±1 mm); inclinación máx {incl:.1f}°", malas)
    return flechas


def simular(w, color, cubo, flechas):
    """Robot que sigue las flechas de su color. Devuelve (ok, camino, notas, usos)."""
    propias = [f for f in flechas if f["color"] == color and f["dir"] is not None]
    cur, rumbo = w.inicio, 0                      # arranca mirando al norte
    camino, notas, usos, vistos = [cur], [], [], set()
    for _ in range(4 * w.R * w.C):
        if cur == cubo:
            return True, camino, notas, usos
        if (cur, rumbo) in vistos:
            notas.append(f"entra en un ciclo en {cur}")
            return False, camino, notas, usos
        vistos.add((cur, rumbo))
        atras = (rumbo + 2) % 4
        opciones = {d: nb for d, nb in w.vecinos(*cur, w.prohibidas) if d != atras}
        if not opciones:
            notas.append(f"callejón sin salida en {cur}")
            return False, camino, notas, usos
        if w.grado(cur) >= 3 or len(opciones) > 1:
            ver = {f["dir"]: f for f in propias if f["celda"] == cur and f["dir"] in opciones}
            if not ver:                            # flecha en la celda de al lado
                ver = {d: f for d, nb in opciones.items() for f in propias
                       if f["celda"] == nb and f["dir"] == d}
            if len(ver) > 1:
                notas.append(f"flechas {color} contradictorias en {cur}: "
                             + ", ".join(NOMBRE_DIR[d] for d in ver))
                return False, camino, notas, usos
            if ver:
                d = next(iter(ver))
                usos.append((len(camino) - 1, d, ver[d]))
            elif len(opciones) == 1:
                d = next(iter(opciones))
            else:
                notas.append(f"bifurcación sin flecha {color} en {cur} (opciones "
                             + "/".join(NOMBRE_DIR[d] for d in opciones) + ")")
                return False, camino, notas, usos
        else:
            d = next(iter(opciones))
        rumbo, cur = d, opciones[d]
        camino.append(cur)
    notas.append("demasiados pasos")
    return False, camino, notas, usos


def probar_senalizacion(w, rep, objetos, flechas):
    for color, (cubo, dep) in objetos.items():
        ok, camino, notas, usos = simular(w, color, cubo, flechas)
        if not ok:
            rep("FALLA", f"recorrido {color}", "el robot no llega al cubo siguiendo "
                "las flechas", notas)
            continue
        dirs = [COMPAS.index((b[0] - a[0], b[1] - a[1])) for a, b in zip(camino, camino[1:])]
        largos = []
        for i, d, f in usos:                       # largo = tramos rectos que siguen
            j = i
            while j < len(dirs) and dirs[j] == d:
                j += 1
            if min(3, j - i) != f["largo"]:
                largos.append(f"{f['nombre']}: L={FLECHA_L[f['largo']] * 1000:.0f} mm "
                              f"pero siguen {j - i} tramo(s) rectos")
        minimo = len(w.ruta(w.inicio, cubo, w.prohibidas)) - 1
        bifs = sum(1 for c in camino[:-1] if w.grado(c) >= 3)
        puentes = puentes_en_ruta(w, camino, w.prohibidas)
        directo = w.ruta(w.inicio, cubo)
        desvio = len(directo) - 1 < minimo
        estado = "FALLA" if largos or bifs < MIN_BIF_CAMINO else "OK"
        extra = largos + [f"camino: {' '.join(NOMBRE_DIR[d] for d in dirs)}"]
        if bifs < MIN_BIF_CAMINO:
            extra.append(f"solo {bifs} bifurcaciones (mínimo {MIN_BIF_CAMINO})")
        rep(estado, f"recorrido {color}",
            f"llega al cubo en {len(camino) - 1} pasos (mínimo {minimo}), {bifs} "
            f"bifurcaciones, {len(usos)} flechas leídas; {len(camino) - 1 - puentes} "
            f"tramos con ruta alternativa"
            + ("; una zona prohibida obliga a desviarse" if desvio else ""), extra)
        if dep == "afuera":
            r2 = w.ruta(cubo, w.inicio, w.prohibidas)
            rep("OK", f"cubo->dep {DEPOSITOS[color]}",
                f"{len(r2)} pasos hasta salir por la entrada, "
                f"{len(r2) - 1 - puentes_en_ruta(w, r2, w.prohibidas)} tramos con ruta "
                "alternativa (sin flechas: el robot vuelve por su mapa)")
        elif dep:
            r2 = w.ruta(cubo, dep, w.prohibidas)
            rep("OK", f"cubo->dep {DEPOSITOS[color]}",
                f"{len(r2) - 1} pasos, {len(r2) - 1 - puentes_en_ruta(w, r2, w.prohibidas)}"
                " tramos con ruta alternativa (sin flechas: el robot se guía por su mapa)")


def dibujar(w, objetos, flechas):
    """Mapa ASCII: # pared, @ isla, S inicio, R/V/A cubo, 1/2/3 depósito,
    X prohibida, número chico = flechas en la celda."""
    marca = {w.inicio: "S"}
    for (color, (cubo, dep)), l in zip(objetos.items(), "RVA"):
        marca[cubo] = l
        if dep and dep != "afuera":
            marca[dep] = str(DEPOSITOS[color])
    marca.update({c: "X" for c in w.prohibidas})
    n_fl = {}
    for f in flechas:
        n_fl[f["celda"]] = n_fl.get(f["celda"], 0) + 1
    filas = []
    for r in range(w.R + 1):
        filas.append("".join("+" + ("--" if w.H[r][c] else "  ") for c in range(w.C)) + "+")
        if r == w.R:
            break
        s = ""
        for c in range(w.C + 1):
            s += "|" if w.V[r][c] else " "
            if c < w.C:
                s += "@@" if w.isla[r][c] else (marca.get((r, c), " ")
                                                + (str(n_fl[(r, c)]) if (r, c) in n_fl else " "))
        filas.append(s)
    return "\n".join(filas)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("mundos", nargs="+", help="archivos .world")
    ap.add_argument("--detalle", action="store_true", help="muestra todo el detalle")
    ap.add_argument("--sin-mapa", action="store_true")
    a = ap.parse_args()
    total = 0
    for ruta in a.mundos:
        w = Mundo(ruta)
        rep = Reporte(a.detalle)
        print(f"\n=== {ruta}: {w.R} x {w.C} celdas ===")
        probar_dimensiones(w, rep)
        if w.inicio is None:
            rep("FALLA", "inicio", "no hay baldosa de inicio ni una única entrada")
            rep.imprimir()
            total += 1
            continue
        probar_perimetro(w, rep)
        probar_islas(w, rep)
        probar_complejidad(w, rep)
        objetos = probar_objetos(w, rep)
        flechas = probar_flechas(w, rep)
        probar_senalizacion(w, rep, objetos, flechas)
        if not a.sin_mapa:
            print(dibujar(w, objetos, flechas))
            print("S inicio, R/V/A cubos, 1/2/3 depósitos, X prohibida, @ isla, "
                  "número = flechas en la celda")
        rep.imprimir()
        print(f"  => {'APROBADO' if not rep.fallas else f'{rep.fallas} FALLA(S)'}")
        total += rep.fallas
    sys.exit(1 if total else 0)


if __name__ == "__main__":
    main()
