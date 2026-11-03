#!/usr/bin/env python3
"""
CAID 2026 - CÓDIGO 5: Ver un .world de Gazebo en RViz2
======================================================
RViz no lee archivos .world. Este nodo de ROS 2 lee el SDF y publica:

  /caid/maze_markers  visualization_msgs/MarkerArray  paredes, islas, marcas, cubos
                      (con sus colores reales; un Marker por <model> con caja o cilindro)
  /map                nav_msgs/OccupancyGrid          mapa 2D de lo que "ve" un sensor
                      a --altura-sensor (útil para comparar con tu SLAM / planificador)

Ambos van con QoS "transient local": RViz los recibe aunque se abra después.
Funciona con cualquier .world con <box>/<cylinder> (el tuyo viejo también).
Se respeta la posición y el giro en Z (yaw) de cada modelo y link.

Uso:
    source /opt/ros/jazzy/setup.bash
    python3 caid_05_rviz.py --world caid_laberinto.world       # publica y queda corriendo
    rviz2 -d caid_maze.rviz                                    # (lo genera este script)

    python3 caid_05_rviz.py --world caid_laberinto.world --chequeo   # sin ROS: solo valida
"""
import argparse
import math
import xml.etree.ElementTree as ET

# =====================================================================
# CONFIGURACIÓN
# =====================================================================
MUNDO = "caid_laberinto.world"
FRAME = "map"                 # Fixed Frame de RViz
RESOLUCION = 0.02             # m/celda del OccupancyGrid (= espesor de pared)
ALTURA_SENSOR = 0.08          # m: altura a la que "mira" el mapa 2D (HC-SR04)
MARGEN = 0.10                 # m alrededor del laberinto en el mapa
SALIDA_RVIZ = "caid_maze.rviz"


# ---------------------------------------------------------------------
# Lectura del SDF (sin ROS)
# ---------------------------------------------------------------------
def _nums(txt, n, defecto=0.0):
    v = [float(x) for x in (txt or "").split()]
    return (v + [defecto] * n)[:n]


def _pose(elem):
    p = elem.find("pose") if elem is not None else None
    return _nums(p.text, 6) if p is not None else [0.0] * 6


def _color(visual):
    mat = visual.find("material") if visual is not None else None
    for tag in ("diffuse", "ambient"):
        e = mat.find(tag) if mat is not None else None
        if e is not None and e.text:
            r, g, b, a = _nums(e.text, 4, 1.0)
            return r, g, b, a
    return 0.6, 0.6, 0.6, 1.0


def leer_mundo(ruta):
    """Devuelve lista de objetos: dict(nombre, tipo, x,y,z, yaw, sx,sy,sz, color, estatico)."""
    raiz = ET.parse(ruta).getroot()
    objs = []
    for modelo in raiz.iter("model"):
        mp = _pose(modelo)
        est = (modelo.findtext("static") or "false").strip().lower() == "true"
        for lk in modelo.findall("link"):
            lp = _pose(lk)
            vis = lk.find("visual")
            geom = vis.find("geometry") if vis is not None else None
            if geom is None:
                continue
            if geom.find("box") is not None:
                tipo = "box"
                sx, sy, sz = _nums(geom.find("box").findtext("size"), 3, 1.0)
            elif geom.find("cylinder") is not None:
                tipo = "cylinder"
                cil = geom.find("cylinder")
                r = float(cil.findtext("radius", "0.5"))
                sx, sy, sz = 2 * r, 2 * r, float(cil.findtext("length", "1.0"))
            else:
                continue                          # planos, esferas, mallas: se omiten
            c, s = math.cos(mp[5]), math.sin(mp[5])   # solo yaw del modelo
            objs.append({
                "nombre": modelo.get("name") + ("" if len(modelo.findall("link")) == 1
                                                 else "/" + lk.get("name")),
                "tipo": tipo,
                "x": mp[0] + c * lp[0] - s * lp[1],
                "y": mp[1] + s * lp[0] + c * lp[1],
                "z": mp[2] + lp[2], "yaw": mp[5] + lp[5],
                "sx": sx, "sy": sy, "sz": sz,
                "color": _color(vis), "estatico": est})
    return objs


def semiancho(o):
    """Semi-extensión en X e Y de la caja envolvente (alineada a ejes) del objeto."""
    if o["tipo"] == "cylinder":
        return o["sx"] / 2, o["sx"] / 2
    c, s = abs(math.cos(o["yaw"])), abs(math.sin(o["yaw"]))
    return c * o["sx"] / 2 + s * o["sy"] / 2, s * o["sx"] / 2 + c * o["sy"] / 2


def limites(objs):
    xs, ys = [], []
    for o in objs:
        hx, hy = semiancho(o)
        xs += [o["x"] - hx, o["x"] + hx]
        ys += [o["y"] - hy, o["y"] + hy]
    return min(xs), min(ys), max(xs), max(ys)


def rasterizar(objs, res, altura, margen):
    """Mapa 2D: celdas ocupadas por objetos estáticos que cruzan 'altura'."""
    obst = [o for o in objs if o["estatico"]
            and o["z"] - o["sz"] / 2 <= altura <= o["z"] + o["sz"] / 2
            and o["sz"] > 0.01 and not o["nombre"].startswith("maze_floor")]
    if not obst:
        raise SystemExit("No hay obstáculos estáticos a esa altura.")
    x0, y0, x1, y1 = limites(obst)
    x0, y0 = x0 - margen, y0 - margen
    ancho = int(math.ceil((x1 + margen - x0) / res))
    alto = int(math.ceil((y1 + margen - y0) / res))
    datos = [0] * (ancho * alto)
    for o in obst:
        c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
        hx, hy = semiancho(o)
        i0 = max(0, int((o["x"] - hx - x0) / res))
        i1 = min(ancho - 1, int((o["x"] + hx - x0) / res))
        j0 = max(0, int((o["y"] - hy - y0) / res))
        j1 = min(alto - 1, int((o["y"] + hy - y0) / res))
        for j in range(j0, j1 + 1):
            py = y0 + (j + 0.5) * res - o["y"]
            for i in range(i0, i1 + 1):
                px = x0 + (i + 0.5) * res - o["x"]
                lx, ly = c * px + s * py, -s * px + c * py   # a coords. locales
                if o["tipo"] == "box":
                    dentro = abs(lx) <= o["sx"] / 2 and abs(ly) <= o["sy"] / 2
                else:
                    dentro = lx * lx + ly * ly <= (o["sx"] / 2) ** 2
                if dentro:
                    datos[j * ancho + i] = 100
    return ancho, alto, x0, y0, datos


def escribir_rviz(ruta, frame, cx, cy, escala):
    """Config de RViz2: Grid + MarkerArray + Map (ambos transient local)."""
    cola = """Topic:
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {t}"""
    txt = f"""Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Cell Size: 0.34
      Plane Cell Count: 40
      Color: 160; 160; 164
    - Class: rviz_default_plugins/MarkerArray
      Name: Laberinto (markers)
      Enabled: true
      {cola.format(t="/caid/maze_markers")}
    - Class: rviz_default_plugins/Map
      Name: Mapa 2D (/map)
      Enabled: false
      Alpha: 0.7
      Color Scheme: map
      {cola.format(t="/map")}
  Global Options:
    Fixed Frame: {frame}
    Background Color: 48; 48; 48
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Name: Vista 3D
      Distance: {600 / escala * 1.3:.2f}
      Focal Point:
        X: {cx:.3f}
        Y: {cy:.3f}
        Z: 0
      Pitch: 0.75
      Yaw: -1.5708
    Saved: ~
Window Geometry:
  Width: 1100
  Height: 900
"""
    with open(ruta, "w") as fh:
        fh.write(txt)


# ---------------------------------------------------------------------
# Nodo ROS 2
# ---------------------------------------------------------------------
def euler_a_cuaternion_z(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def publicar(objs, grid, frame, res):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    class Nodo(Node):
        def __init__(self):
            super().__init__("caid_maze_viz")
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.pm = self.create_publisher(MarkerArray, "/caid/maze_markers", qos)
            self.pg = self.create_publisher(OccupancyGrid, "/map", qos)
            self.msg_m = self._markers()
            self.msg_g = self._grid()
            self.timer = self.create_timer(2.0, self._pub)
            self._pub()

        def _markers(self):
            arr = MarkerArray()
            for i, o in enumerate(objs):
                m = Marker()
                m.header.frame_id = frame
                m.ns, m.id = "caid", i
                m.type = Marker.CUBE if o["tipo"] == "box" else Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = \
                    o["x"], o["y"], o["z"]
                (m.pose.orientation.x, m.pose.orientation.y,
                 m.pose.orientation.z, m.pose.orientation.w) = \
                    euler_a_cuaternion_z(o["yaw"])
                m.scale.x, m.scale.y, m.scale.z = o["sx"], o["sy"], o["sz"]
                m.color.r, m.color.g, m.color.b, m.color.a = o["color"]
                arr.markers.append(m)
            return arr

        def _grid(self):
            ancho, alto, x0, y0, datos = grid
            g = OccupancyGrid()
            g.header.frame_id = frame
            g.info.resolution = res
            g.info.width, g.info.height = ancho, alto
            g.info.origin.position.x, g.info.origin.position.y = x0, y0
            g.info.origin.orientation.w = 1.0
            g.data = datos
            return g

        def _pub(self):
            now = self.get_clock().now().to_msg()
            for m in self.msg_m.markers:
                m.header.stamp = now
            self.msg_g.header.stamp = now
            self.msg_g.info.map_load_time = now
            self.pm.publish(self.msg_m)
            self.pg.publish(self.msg_g)

    rclpy.init()
    nodo = Nodo()
    nodo.get_logger().info(f"Publicando {len(objs)} markers en /caid/maze_markers "
                           f"y el mapa 2D en /map (frame '{frame}')")
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    nodo.destroy_node()
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--world", default=MUNDO)
    ap.add_argument("--frame", default=FRAME)
    ap.add_argument("--resolucion", type=float, default=RESOLUCION)
    ap.add_argument("--altura-sensor", type=float, default=ALTURA_SENSOR)
    ap.add_argument("--rviz", default=SALIDA_RVIZ, help="config .rviz a generar")
    ap.add_argument("--chequeo", action="store_true",
                    help="solo lee el mundo y muestra estadísticas (no usa ROS)")
    a = ap.parse_args()

    objs = leer_mundo(a.world)
    x0, y0, x1, y1 = limites([o for o in objs if o["sz"] > 0.01])
    grid = rasterizar(objs, a.resolucion, a.altura_sensor, MARGEN)
    ocup = sum(1 for v in grid[4] if v)
    print(f"{a.world}: {len(objs)} objetos (box/cylinder). "
          f"Extensión x[{x0:.2f},{x1:.2f}] y[{y0:.2f},{y1:.2f}] m")
    print(f"Mapa 2D a z={a.altura_sensor} m: {grid[0]}x{grid[1]} celdas de "
          f"{a.resolucion} m, {ocup} ocupadas")

    escala = round(600 / max(x1 - x0, y1 - y0), 1)     # px por metro aprox.
    escribir_rviz(a.rviz, a.frame, (x0 + x1) / 2, (y0 + y1) / 2, escala)
    print(f"Config de RViz escrita en {a.rviz}  ->  rviz2 -d {a.rviz}")
    if a.chequeo:
        return
    publicar(objs, grid, a.frame, a.resolucion)


if __name__ == "__main__":
    main()
