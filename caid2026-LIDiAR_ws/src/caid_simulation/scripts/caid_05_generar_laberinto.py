#!/usr/bin/env python3
"""
CAID 2026 - CÓDIGO 5: Generador procedural de laberintos con islas y bucles
===========================================================================
Genera un laberinto de complejidad media-alta y lo guarda en un JSON con el mismo
formato que lee caid_04_a_world.py (matriz / tipos / islas / inicio), más las
posiciones de los cubos y de los depósitos.

Cómo se arma (teoría de grafos)
  1. ISLAS. Se ubican bloques rectangulares sólidos (1x1, 1x2, 2x2, ...) dejando
     al menos una celda libre entre ellos y con el borde. Así cada isla queda
     rodeada de pasillo.
  2. ÁRBOL. Sobre las celdas libres se talla un árbol de expansión (spanning tree):
     un laberinto "perfecto", con un solo camino entre dos celdas cualesquiera.
       - "dfs"  (backtracker recursivo): pasillos largos y pocas ramas.
       - "prim" (Prim aleatorio): muchas ramas cortas y callejones.
  3. ISLAS FLOTANTES. Una isla solo genera rutas alternativas si hay un BUCLE de
     pasillo que la rodea. En el grafo de PAREDES (los postes de las esquinas son
     nodos y las paredes son aristas), eso pasa cuando el contorno de la isla NO
     está conectado por paredes con el perímetro. Mientras lo esté, se saca una
     pared del camino isla -> perímetro.
  4. BUCLES EXTRA. Se sacan más paredes entre celdas lejanas en el árbol (gran
     distancia BFS). Así cada bucle es una ruta alternativa larga y no un simple
     "atajo" de dos celdas. No se crean salas abiertas de 2x2 (un poste sin
     paredes) ni, por defecto, cruces de 4 salidas (dejan sin paredes para las
     flechas).
  5. OBJETIVOS. Los cubos y los depósitos van en callejones sin salida, así sus
     cilindros no tapan el paso. Los cubos se eligen con muchas bifurcaciones en el
     camino desde el inicio; cada depósito, lejos de su cubo.
  6. ZONAS PROHIBIDAS. Se ponen sobre el camino más corto hacia un cubo, pero
     solo en celdas que NO son puntos de articulación (sacarlas no desconecta
     nada). El robot está obligado a tomar la ruta alternativa.
  7. CONTROL. Se verifica que todo sea alcanzable sin pisar zonas prohibidas, que
     cada camino tenga suficientes bifurcaciones y que todas se puedan señalizar
     con flechas en pared. Si algo falla se reintenta con la semilla siguiente.

Configuración (línea de comandos o PRESETS más abajo)
  Dimensiones : --filas, --columnas. Cada celda mide 0.32 m de pasillo libre +
                0.02 m de pared = 0.34 m. El campo es de 4 x 6 m como máximo:
                hasta 11 columnas x 17 filas.
  Complejidad : --algoritmo dfs|prim, --recto (0-1: tendencia del dfs a seguir
                derecho), --bucles (fracción de celdas que se convierten en bucles
                extra: 0.05 = baja, 0.10 = media, 0.15+ = alta),
                --min-bifurcaciones (por camino inicio -> cubo), --prohibidas.
  Islas       : --islas (cantidad) y --tam-islas (tamaños posibles "1x1,1x2,2x2").
                --islas 0 genera un laberinto sin islas.

Uso:
    python3 caid_05_generar_laberinto.py --preset media --semilla 7 --salida laberinto_2.json
    python3 caid_05_generar_laberinto.py --preset alta  --semilla 3 --salida laberinto_3.json
    python3 caid_05_generar_laberinto.py --filas 12 --columnas 9 --islas 4 --bucles 0.12
Después:
    python3 caid_04_a_world.py --entrada laberinto_2.json --flechas-auto --salida caid_laberinto_2.world
    python3 caid_06_probar_laberinto.py caid_laberinto_2.world
"""
import argparse
import json
import random
from collections import deque

# =====================================================================
# CONFIGURACIÓN
# =====================================================================
PASO = 0.34                     # m entre ejes de pared (0.32 libre + 0.02 pared)
CAMPO_MAX = (4.0, 6.0)          # m, ancho x largo del campo (reglamento Art. 15)

# Presets de complejidad. "media" y "alta" son más grandes que el laberinto
# original (9 filas x 7 columnas = 63 celdas).
PRESETS = {
    "media": dict(filas=11, columnas=9, islas=4, tam_islas="1x1,1x2,2x1,1x3",
                  algoritmo="dfs", recto=0.55, bucles=0.10, prohibidas=0,
                  min_bifurcaciones=3),
    "alta": dict(filas=13, columnas=10, islas=5, tam_islas="1x1,2x2,1x2,2x1,1x3,3x1",
                 algoritmo="prim", recto=0.0, bucles=0.14, prohibidas=0,
                 min_bifurcaciones=4),
}
COLORES = ("rojo", "verde", "azul")     # cubo rojo -> Depósito 1, verde -> 2, azul -> 3
T_LIBRE, T_ISLA, T_INICIO, T_META, T_PROHIBIDA = 0, 1, 2, 3, 4
COMPAS = [(-1, 0), (0, 1), (1, 0), (0, -1)]     # N, E, S, O como (dfila, dcol)


class Laberinto:
    """Matriz M de (2R+1) x (2C+1): celdas en (impar, impar), paredes en
    (par, impar) horizontales y (impar, par) verticales, postes en (par, par).
    1 = sólido (pared / isla), 0 = libre."""

    def __init__(self, R, C):
        self.R, self.C = R, C
        self.M = [[1] * (2 * C + 1) for _ in range(2 * R + 1)]
        self.tipos = [[T_LIBRE] * C for _ in range(R)]
        self.islas = []
        self.inicio = None

    # ---- consultas básicas ----------------------------------------------
    def libre(self, r, c):
        return 0 <= r < self.R and 0 <= c < self.C and self.tipos[r][c] != T_ISLA

    def pared(self, r, c, d):
        """Índice en M de la pared de la celda (r, c) en la dirección d."""
        return 2 * r + 1 + COMPAS[d][0], 2 * c + 1 + COMPAS[d][1]

    def vecinos(self, r, c, evitar=()):
        """Celdas a las que se pasa desde (r, c) (pared abierta)."""
        for d, (dr, dc) in enumerate(COMPAS):
            nr, nc = r + dr, c + dc
            i, j = self.pared(r, c, d)
            if self.libre(nr, nc) and self.M[i][j] == 0 and (nr, nc) not in evitar:
                yield d, (nr, nc)

    def grado(self, r, c):
        return sum(1 for _ in self.vecinos(r, c))

    def celdas_libres(self):
        return [(r, c) for r in range(self.R) for c in range(self.C) if self.libre(r, c)]

    def bfs(self, origen, evitar=()):
        """Distancias y padres desde origen, sin pasar por las celdas de evitar."""
        dist, padre, cola = {origen: 0}, {origen: None}, deque([origen])
        while cola:
            cur = cola.popleft()
            for _, nb in self.vecinos(*cur, evitar=evitar):
                if nb not in dist:
                    dist[nb], padre[nb] = dist[cur] + 1, cur
                    cola.append(nb)
        return dist, padre

    def ruta(self, a, b, evitar=()):
        _, padre = self.bfs(a, evitar)
        if b not in padre:
            return None
        out = [b]
        while padre[out[-1]] is not None:
            out.append(padre[out[-1]])
        return out[::-1]

    # ---- grafo de paredes (postes = nodos) --------------------------------
    def paredes_de_poste(self, pr, pc):
        """Paredes (índices en M) que tocan el poste (pr, pc)."""
        for dr, dc in COMPAS:
            i, j = pr + dr, pc + dc
            if 0 <= i <= 2 * self.R and 0 <= j <= 2 * self.C and self.M[i][j] == 1:
                yield i, j

    def postes_de_pared(self, i, j):
        return ((i - 1, j), (i + 1, j)) if i % 2 else ((i, j - 1), (i, j + 1))

    def en_perimetro(self, pr, pc):
        return pr in (0, 2 * self.R) or pc in (0, 2 * self.C)

    def camino_isla_perimetro(self, isla):
        """Paredes que unen el contorno de la isla con el perímetro (BFS en el grafo
        de paredes) o None si la isla ya está rodeada por un bucle de pasillo."""
        r0, c0, h, w = isla["fila"], isla["col"], isla["alto"], isla["ancho"]
        inicio = [(2 * r0 + a, 2 * c0 + b) for a in range(0, 2 * h + 1, 2)
                  for b in range(0, 2 * w + 1, 2)]
        padre, cola = {p: None for p in inicio}, deque(inicio)
        while cola:
            p = cola.popleft()
            if self.en_perimetro(*p):
                camino = []
                while padre[p] is not None:
                    p, pared = padre[p]
                    camino.append(pared)
                return camino
            for pared in self.paredes_de_poste(*p):
                for q in self.postes_de_pared(*pared):
                    if q != p and q not in padre:
                        padre[q] = (p, pared)
                        cola.append(q)
        return None

    def se_puede_sacar(self, i, j, permitir_cruces):
        """Una pared interior entre dos celdas libres se puede sacar si no deja un
        poste suelto (sala abierta de 2x2) ni, salvo permiso, un cruce de 4."""
        if self.M[i][j] != 1 or i in (0, 2 * self.R) or j in (0, 2 * self.C):
            return False
        a, b = self.celdas_de_pared(i, j)
        if not (self.libre(*a) and self.libre(*b)):
            return False
        if not permitir_cruces and (self.grado(*a) >= 3 or self.grado(*b) >= 3):
            return False
        return all(sum(1 for _ in self.paredes_de_poste(*p)) >= 2
                   for p in self.postes_de_pared(i, j))

    def celdas_de_pared(self, i, j):
        if i % 2 == 0:
            return ((i - 1) // 2, (j - 1) // 2), ((i + 1) // 2, (j - 1) // 2)
        return ((i - 1) // 2, (j - 1) // 2), ((i - 1) // 2, (j + 1) // 2)


# =====================================================================
# PASOS DE GENERACIÓN
# =====================================================================
def ubicar_islas(lab, n, tamanos, rng):
    """Islas rectangulares con margen de 1 celda entre ellas y con el borde.
    Ese margen garantiza el pasillo alrededor (posible bucle) y que las celdas
    libres sigan conectadas."""
    ocupado = set()                          # celdas de isla + su margen
    for _ in range(n):
        for _intento in range(300):
            h, w = rng.choice(tamanos)
            r0 = rng.randint(1, lab.R - 1 - h)
            c0 = rng.randint(1, lab.C - 1 - w)
            if r0 + h > lab.R - 2:           # la fila de abajo queda libre (inicio)
                continue
            bloque = {(r0 + a, c0 + b) for a in range(-1, h + 1) for b in range(-1, w + 1)}
            if bloque & ocupado:
                continue
            ocupado |= bloque
            lab.islas.append({"fila": r0, "col": c0, "alto": h, "ancho": w})
            for a in range(h):
                for b in range(w):
                    lab.tipos[r0 + a][c0 + b] = T_ISLA
            break
        else:
            return False                     # no entró la isla
    for r, c in lab.celdas_libres():
        lab.M[2 * r + 1][2 * c + 1] = 0
    return True


def tallar_arbol(lab, algoritmo, recto, rng):
    """Árbol de expansión sobre las celdas libres (laberinto perfecto)."""
    libres = lab.celdas_libres()
    inicio = rng.choice(libres)
    visit = {inicio}

    def abrir(a, d):
        i, j = lab.pared(*a, d)
        lab.M[i][j] = 0

    def candidatos(cel):
        return [(d, (cel[0] + dr, cel[1] + dc)) for d, (dr, dc) in enumerate(COMPAS)
                if lab.libre(cel[0] + dr, cel[1] + dc)
                and (cel[0] + dr, cel[1] + dc) not in visit]

    if algoritmo == "dfs":
        # Backtracker: avanza mientras puede; con probabilidad "recto" repite la
        # dirección anterior -> pasillos rectos más largos.
        pila, ultima = [inicio], None
        while pila:
            cel = pila[-1]
            op = candidatos(cel)
            if not op:
                pila.pop()
                ultima = None
                continue
            seguir = [o for o in op if o[0] == ultima]
            d, nb = seguir[0] if seguir and rng.random() < recto else rng.choice(op)
            abrir(cel, d)
            visit.add(nb)
            pila.append(nb)
            ultima = d
    else:
        # Prim: crece desde una frontera de paredes elegidas al azar -> ramas cortas.
        frontera = [(inicio, d) for d, _ in candidatos(inicio)]
        while frontera:
            cel, d = frontera.pop(rng.randrange(len(frontera)))
            nb = (cel[0] + COMPAS[d][0], cel[1] + COMPAS[d][1])
            if nb in visit:
                continue
            abrir(cel, d)
            visit.add(nb)
            frontera += [(nb, d2) for d2, _ in candidatos(nb)]
    return len(visit) == len(libres)


def soltar_islas(lab, permitir_cruces, rng):
    """Saca paredes hasta que cada isla quede rodeada por un bucle de pasillo."""
    abiertas = 0
    for isla in lab.islas:
        for _ in range(40):
            camino = lab.camino_isla_perimetro(isla)
            if camino is None:
                break
            opciones = [p for p in camino if lab.se_puede_sacar(*p, permitir_cruces)]
            if not opciones:                 # relajar: aceptar un cruce de 4
                opciones = [p for p in camino if lab.se_puede_sacar(*p, True)]
            if not opciones:
                return None
            i, j = rng.choice(opciones)
            lab.M[i][j] = 0
            abiertas += 1
        else:
            return None
    return abiertas


def agregar_bucles(lab, cantidad, permitir_cruces, rng, min_largo=6):
    """Saca 'cantidad' paredes; en cada paso, de una muestra al azar elige la que une
    celdas más lejanas -> bucles largos = rutas alternativas de verdad."""
    hechas = 0
    for _ in range(cantidad):
        cand = [(i, j) for i in range(1, 2 * lab.R) for j in range(1, 2 * lab.C)
                if (i + j) % 2 == 1 and lab.se_puede_sacar(i, j, permitir_cruces)]
        if not cand:
            break
        mejor, mejor_d = None, -1
        for i, j in rng.sample(cand, min(15, len(cand))):
            a, b = lab.celdas_de_pared(i, j)
            d = lab.bfs(a)[0].get(b, 10 ** 6)
            if d > mejor_d:
                mejor, mejor_d = (i, j), d
        if mejor_d < min_largo:
            continue
        lab.M[mejor[0]][mejor[1]] = 0
        hechas += 1
    return hechas


def es_bifurcacion(lab, cel):
    """>= 3 salidas. En el inicio la entrada cuenta: con 2 caminos ya hay que elegir."""
    return lab.grado(*cel) + (cel == lab.inicio) >= 3


def senalizable(lab, ruta):
    """Repite la regla de caid_04_a_world.py: en cada bifurcación la flecha va en una
    pared paralela al avance, de esa celda o de la siguiente. Si va en la siguiente
    y esa también es bifurcación con otro sentido, el robot vería dos flechas del
    mismo color contradictorias (o con largos medidos desde otra celda): se
    rechaza si la siguiente también es bifurcación."""
    dirs = [COMPAS.index((b[0] - a[0], b[1] - a[1])) for a, b in zip(ruta, ruta[1:])]

    def lateral(cel, d):
        return any(lab.M[i][j] == 1 for i, j in
                   (lab.pared(*cel, (d + 1) % 4), lab.pared(*cel, (d + 3) % 4)))

    for i, cel in enumerate(ruta[:-1]):
        if not es_bifurcacion(lab, cel) or lateral(cel, dirs[i]):
            continue
        sig = ruta[i + 1]
        if not lateral(sig, dirs[i]):
            return False
        if es_bifurcacion(lab, sig):
            return False
    return True


def articulaciones(lab, evitar):
    """Puntos de articulación (Tarjan) del grafo de celdas sin 'evitar'."""
    disc, low, res, t = {}, {}, set(), [0]
    for raiz in lab.celdas_libres():
        if raiz in disc or raiz in evitar:
            continue
        pila = [(raiz, None, iter(list(lab.vecinos(*raiz, evitar=evitar))))]
        disc[raiz] = low[raiz] = t[0]
        hijos_raiz = 0
        while pila:
            v, p, it = pila[-1]
            avanzo = False
            for _, w in it:
                if w == p:
                    continue
                if w in disc:
                    low[v] = min(low[v], disc[w])
                else:
                    t[0] += 1
                    disc[w] = low[w] = t[0]
                    pila.append((w, v, iter(list(lab.vecinos(*w, evitar=evitar)))))
                    if v == raiz:
                        hijos_raiz += 1
                    avanzo = True
                    break
            if not avanzo:
                pila.pop()
                if p is not None:
                    low[p] = min(low[p], low[v])
                    if p != raiz and low[v] >= disc[p]:
                        res.add(p)
        if hijos_raiz > 1:
            res.add(raiz)
    return res


def ubicar_objetivos(lab, n_prohibidas, min_bif, rng):
    """Inicio, cubos, zonas prohibidas y depósitos. Devuelve dict o None."""
    R, C = lab.R, lab.C
    fila_inicio = [(R - 1, c) for c in range(C) if lab.libre(R - 1, c)
                   and abs(c - (C - 1) / 2) <= C / 4]
    inicio = rng.choice(fila_inicio)
    lab.inicio = inicio
    lab.M[2 * R][2 * inicio[1] + 1] = 0      # entrada abierta (igual que el conversor)
    dist0 = lab.bfs(inicio)[0]
    callejones = [c for c in lab.celdas_libres()
                  if lab.grado(*c) == 1 and c != inicio and dist0[c] >= 6]
    if len(callejones) < 6:
        return None

    def bifs(ruta):
        return sum(1 for cel in ruta[:-1] if es_bifurcacion(lab, cel))

    # Cubos: puntaje = bifurcaciones en el camino + distancia, con ruido; entre sí
    # separados para que cada color recorra otra zona.
    puntaje = {c: bifs(lab.ruta(inicio, c)) * 3 + dist0[c] / 3 + rng.random() * 4
               for c in callejones}
    cubos = []
    for c in sorted(callejones, key=puntaje.get, reverse=True):
        if all(lab.bfs(c)[0][o] >= 6 for o in cubos):
            cubos.append(c)
        if len(cubos) == 3:
            break
    if len(cubos) < 3:
        return None

    # Zonas prohibidas sobre el camino más corto a un cubo -> obligan a desviarse.
    prohibidas = set()
    clave = {inicio, *cubos}
    for k in range(n_prohibidas):
        art = articulaciones(lab, prohibidas)
        ruta = lab.ruta(inicio, cubos[k % 3], evitar=prohibidas)
        cand = [c for c in ruta[2:-2] if c not in art and lab.grado(*c) == 2
                and all(abs(c[0] - o[0]) + abs(c[1] - o[1]) > 1 for o in clave)]
        if not cand:
            cand = [c for c in lab.celdas_libres() if c not in art and c not in clave
                    and lab.grado(*c) == 2 and dist0[c] >= 3 and c not in prohibidas]
        if not cand:
            return None
        prohibidas.add(rng.choice(cand))

    # Depósitos: callejones libres, lejos de su cubo.
    resto = [c for c in callejones if c not in cubos and c not in prohibidas]
    depositos = []
    for cubo in cubos:
        d = lab.bfs(cubo, evitar=prohibidas)[0]
        opciones = sorted((c for c in resto if c in d and c not in depositos),
                          key=lambda c: d[c] + rng.random() * 4, reverse=True)
        if not opciones:
            return None
        depositos.append(opciones[0])

    # Controles finales
    alcanzable = lab.bfs(inicio, evitar=prohibidas)[0]
    if any(o not in alcanzable for o in cubos + depositos):
        return None
    for cubo in cubos:
        ruta = lab.ruta(inicio, cubo, evitar=prohibidas)
        if bifs(ruta) < min_bif or not senalizable(lab, ruta):
            return None
    return {"inicio": inicio, "cubos": cubos, "prohibidas": sorted(prohibidas),
            "depositos": depositos}


def generar(p, semilla, intentos=500):
    """Reintenta con semillas consecutivas hasta que se cumplen todas las reglas."""
    tamanos = [tuple(int(v) for v in t.split("x")) for t in p["tam_islas"].split(",")]
    for k in range(intentos):
        rng = random.Random(semilla + k)
        lab = Laberinto(p["filas"], p["columnas"])
        if not ubicar_islas(lab, p["islas"], tamanos, rng):
            continue
        if not tallar_arbol(lab, p["algoritmo"], p["recto"], rng):
            continue
        sueltas = soltar_islas(lab, p["permitir_cruces"], rng)
        if sueltas is None:
            continue
        n_libres = len(lab.celdas_libres())
        objetivo = max(0, round(p["bucles"] * n_libres) - sueltas)
        agregar_bucles(lab, objetivo, p["permitir_cruces"], rng)
        obj = ubicar_objetivos(lab, p["prohibidas"], p["min_bifurcaciones"], rng)
        if obj is None:
            continue
        return lab, obj, semilla + k
    raise SystemExit("No se encontró un laberinto válido; probá otra semilla o "
                     "menos islas / menos bifurcaciones mínimas.")


def metricas(lab, obj):
    libres = lab.celdas_libres()
    aristas = sum(lab.grado(*c) for c in libres) // 2
    grados = [lab.grado(*c) for c in libres]
    return {"celdas_libres": len(libres), "pasillos": aristas,
            "bucles_independientes": aristas - len(libres) + 1,
            "bifurcaciones": sum(g >= 3 for g in grados),
            "cruces_4": sum(g == 4 for g in grados),
            "callejones": sum(g == 1 for g in grados),
            "islas": len(lab.islas)}


def dibujar(lab, obj):
    """Mapa ASCII: # pared, @ isla, S inicio, R/V/A cubo, 1/2/3 depósito, X prohibida."""
    marca = {obj["inicio"]: "S"}
    marca.update({c: l for c, l in zip(obj["cubos"], "RVA")})
    marca.update({c: l for c, l in zip(obj["depositos"], "123")})
    marca.update({c: "X" for c in obj["prohibidas"]})
    filas = []
    for i, fila in enumerate(lab.M):
        s = ""
        for j, v in enumerate(fila):
            if i % 2 and j % 2:
                cel = (i // 2, j // 2)
                s += "@@" if lab.tipos[cel[0]][cel[1]] == T_ISLA else \
                    (marca.get(cel, " ") * 2)
            else:
                s += ("##" if v else "  ")
        filas.append(s)
    return "\n".join(filas)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--preset", choices=PRESETS, default="media")
    ap.add_argument("--filas", type=int)
    ap.add_argument("--columnas", type=int)
    ap.add_argument("--islas", type=int, help="cantidad de islas (0 = sin islas)")
    ap.add_argument("--tam-islas", help='tamaños posibles, p. ej. "1x1,1x2,2x2"')
    ap.add_argument("--algoritmo", choices=["dfs", "prim"])
    ap.add_argument("--recto", type=float, help="0-1, solo dfs: pasillos rectos")
    ap.add_argument("--bucles", type=float, help="fracción de celdas -> bucles extra")
    ap.add_argument("--prohibidas", type=int, help="cantidad de zonas prohibidas")
    ap.add_argument("--min-bifurcaciones", type=int,
                    help="mínimo de bifurcaciones en cada camino inicio -> cubo")
    ap.add_argument("--permitir-cruces", action="store_true",
                    help="permite cruces de 4 salidas al agregar bucles")
    ap.add_argument("--semilla", type=int, default=1)
    ap.add_argument("--salida", default="laberinto_generado.json")
    a = ap.parse_args()

    p = dict(PRESETS[a.preset], permitir_cruces=a.permitir_cruces)
    for k in p:
        v = getattr(a, k, None)
        if v is not None and k != "permitir_cruces":
            p[k] = v
    ancho, largo = p["columnas"] * PASO + 0.02, p["filas"] * PASO + 0.02
    if ancho > CAMPO_MAX[0] or largo > CAMPO_MAX[1]:
        raise SystemExit(f"{ancho:.2f} x {largo:.2f} m no entra en el campo de "
                         f"{CAMPO_MAX[0]} x {CAMPO_MAX[1]} m")

    lab, obj, semilla = generar(p, a.semilla)
    for r, c in obj["prohibidas"]:
        lab.tipos[r][c] = T_PROHIBIDA
    lab.tipos[obj["inicio"][0]][obj["inicio"][1]] = T_INICIO
    m = metricas(lab, obj)
    datos = {
        "matriz": lab.M, "tipos": lab.tipos, "islas": lab.islas,
        "inicio": list(obj["inicio"]),
        "cubos": {col: list(c) for col, c in zip(COLORES, obj["cubos"])},
        "depositos": {col: list(c) for col, c in zip(COLORES, obj["depositos"])},
        "generador": {"semilla": semilla, "parametros": p, "metricas": m},
    }
    with open(a.salida, "w") as fh:
        json.dump(datos, fh)
    print(dibujar(lab, obj))
    print(f"\n{a.salida}: {p['filas']}x{p['columnas']} celdas ({ancho:.2f} x "
          f"{largo:.2f} m), semilla {semilla}")
    print("  " + ", ".join(f"{k}={v}" for k, v in m.items()))
    print("  S inicio, R/V/A cubos, 1/2/3 depósitos, X prohibida, @ isla")


if __name__ == "__main__":
    main()
