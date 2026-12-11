"""
Tests de la lógica de percepción con imágenes sintéticas (sin ROS).

Correr:  cd caid2026-LIDiAR_ws/src/caid_perception && python3 -m pytest test/test_perception.py -v
"""

import math

from caid_perception.arrows import (analyze_arrow_contour, ArrowParams, BACK, detect_arrows,
                                    direction_from_angle, FORWARD, LEFT, RIGHT)
from caid_perception.colors import COLOR_BLUE, COLOR_RED, ColorClass, DEFAULT_COLORS
from caid_perception.cubes import CubeParams, detect_cubes, pick_target
from caid_perception.ground_projection import camera_pose_from_urdf, GroundProjector
from caid_perception.tracking import ArrowTracker, TrackerParams
import cv2
import numpy as np
import pytest

# Cámara VGA típica de la OV2640 (~66 grados de campo horizontal)
K = np.array([[490.0, 0, 320.0], [0, 490.0, 240.0], [0, 0, 1]])
D = np.zeros(5)
# mismos números que el URDF: cam_x 0.07, cam_z 0.11 sobre base_link, base_link a 0.033 del piso
R_GC, T_GC = camera_pose_from_urdf(0.07, 0.11, 0.35, base_height=0.033)
COLORS = [ColorClass(n, DEFAULT_COLORS[n]) for n in ('red', 'green', 'blue')]
BGR = {'red': (30, 30, 200), 'green': (40, 170, 40), 'blue': (200, 60, 20)}


def projector():
    return GroundProjector(K, D, R_GC, T_GC)


def world_to_pixel(pts_g):
    """Proyecta puntos del frame del piso a la imagen (modelo pinhole)."""
    R_cg = R_GC.T
    pc = (R_cg @ (np.asarray(pts_g, float) - T_GC).T).T
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


# Anexo del reglamento final: cuerpo 10 mm de ancho, punta 70 de ancho x 50 de alto.
TIP_MM = 50
HEAD_W_MM = 70


def arrow_polygon_mm(body_len, head_w=HEAD_W_MM, head_l=TIP_MM):
    return np.array([(-5, 0), (5, 0), (5, body_len), (head_w / 2, body_len),
                     (0, body_len + head_l), (-head_w / 2, body_len), (-5, body_len)], float)


def draw_arrow(img, body_len, px_per_mm, rot_deg, center, color, head_w=HEAD_W_MM,
               head_l=TIP_MM):
    P = arrow_polygon_mm(body_len, head_w, head_l)
    P[:, 1] -= (body_len + head_l) / 2
    th = math.radians(rot_deg)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    Q = (P @ R.T) * px_per_mm
    Q[:, 1] *= -1                       # en la imagen v crece hacia abajo
    Q += np.array(center)
    cv2.fillPoly(img, [np.round(Q).astype(np.int32)], color)


# ------------------------------------------------------------------ proyección
@pytest.mark.parametrize('x,y', [(0.20, 0.0), (0.35, 0.08), (0.6, -0.15), (1.0, 0.2)])
def test_ground_projection_roundtrip(x, y):
    u, v = world_to_pixel([[x, y, 0.0]])[0]
    p = projector().project(u, v)
    assert p is not None
    assert abs(p[0] - x) < 1e-6 and abs(p[1] - y) < 1e-6


def test_projection_rejects_horizon():
    # un píxel bien arriba en la imagen mira por encima del horizonte
    assert projector().project(320, 5) is None


# ------------------------------------------------------------------ cubos
def render_cube(img, x, y, size=0.02, color=(30, 30, 200)):
    h = size / 2
    corners = [(x + dx, y + dy, z) for dx in (-h, h) for dy in (-h, h) for z in (0, size)]
    uv = world_to_pixel(corners)
    hull = cv2.convexHull(np.round(uv).astype(np.int32))
    cv2.fillConvexPoly(img, hull, color)


@pytest.mark.parametrize('x,y', [(0.23, 0.0), (0.30, 0.05), (0.45, -0.08), (0.7, 0.1)])
def test_cube_position(x, y):
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube(img, x, y)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    cubes = detect_cubes(hsv, COLORS, CubeParams(ranging='ground'), projector())
    assert len(cubes) == 1
    c = cubes[0]
    assert c.color_id == COLOR_RED
    assert c.position is not None
    # error en el piso < 1 cm (solo hay error de rasterización)
    assert np.hypot(c.position[0] - x, c.position[1] - y) < 0.01


def test_blind_zone():
    """
    Con la pose PROVISORIA del URDF, el piso visible empieza a ~0.21 m.

    Si al medir el robot real este número queda más lejos que el punto de
    agarre de la pinza, el último tramo de la aproximación es a ciegas.
    """
    d = projector().nearest_visible(640, 480)
    assert 0.19 < d < 0.23
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube(img, 0.15, 0.0)                      # dentro de la zona ciega
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    assert detect_cubes(hsv, COLORS, CubeParams(ranging='ground'), projector()) == []


def test_big_red_blob_is_not_a_cube():
    # una mancha roja de 8 cm en el piso: el tamaño físico la descarta
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube(img, 0.35, 0.0, size=0.08)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    assert detect_cubes(hsv, COLORS, CubeParams(ranging='ground'), projector()) == []


def test_pick_target_by_color_and_distance():
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube(img, 0.25, 0.06, color=BGR['red'])
    render_cube(img, 0.40, -0.06, color=BGR['red'])
    render_cube(img, 0.30, 0.0, color=BGR['blue'])
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    cubes = detect_cubes(hsv, COLORS, CubeParams(ranging='ground'), projector())
    assert len(cubes) == 3
    red = pick_target(cubes, COLOR_RED)
    assert abs(red.position[0] - 0.25) < 0.01        # el rojo más cercano
    assert pick_target(cubes, COLOR_BLUE).color_id == COLOR_BLUE
    assert pick_target(cubes, None).position[0] < 0.26


# ------------------------------------------------------------------ cubos sobre plataforma
# Pista real (29/10): los cubos están sobre una plataforma ~a la altura de la cámara.
K3660 = np.array([[751.35, 0, 328.93], [0, 752.27, 261.87], [0, 0, 1]])   # calibración real


def render_cube_3d(img, R_gc, t_gc, Kc, center, size=0.02, yaw_deg=0.0, color=(30, 30, 200)):
    """Cubo de centro 'center' (frame del piso), girado yaw alrededor de z."""
    h = size / 2
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
    corners = np.array([[dx, dy, dz] for dx in (-h, h) for dy in (-h, h) for dz in (-h, h)])
    pts = (Rz @ corners.T).T + np.asarray(center)
    pc = (R_gc.T @ (pts - t_gc).T).T
    uv = (Kc @ pc.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    cv2.fillConvexPoly(img, cv2.convexHull(np.round(uv).astype(np.int32)), color)


@pytest.mark.parametrize('x,y', [(0.15, 0.0), (0.25, 0.04), (0.40, -0.06), (0.60, 0.08)])
@pytest.mark.parametrize('yaw', [0, 20, 45])
@pytest.mark.parametrize('pitch,cam_z', [(0.0, 0.10), (0.15, 0.13)])
def test_cube_on_platform_size_ranging(x, y, yaw, pitch, cam_z):
    # cámara horizontal a 10 cm (misma altura que el centro del cubo) o inclinada 8.6
    # grados y 3 cm más alta: la intersección con un plano no serviría en el primer caso
    R_gc, t_gc = camera_pose_from_urdf(0.07, cam_z, pitch)
    proj = GroundProjector(K3660, np.zeros(5), R_gc, t_gc)
    center = (x, y, 0.10)                        # plataforma de 9 cm + medio cubo
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube_3d(img, R_gc, t_gc, K3660, center, yaw_deg=yaw)
    cubes = detect_cubes(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS, CubeParams(), proj)
    ys, xs = np.nonzero(img[:, :, 2] == 200)
    if ys.max() >= 477 or ys.min() <= 2 or xs.min() <= 2 or xs.max() >= 637:
        assert all(c.position is None for c in cubes)    # cortado: se ve pero no se estima
        return
    assert len(cubes) == 1 and cubes[0].position is not None
    p = cubes[0].position
    dist = math.hypot(x - t_gc[0], y)
    # error de rasterización: ~1 px sobre la altura aparente (25-100 px)
    assert np.linalg.norm(p - np.array(center)) < 0.05 * dist + 0.003


def test_platform_height_rejects_same_color_elsewhere():
    R_gc, t_gc = camera_pose_from_urdf(0.07, 0.13, 0.15)
    proj = GroundProjector(K3660, np.zeros(5), R_gc, t_gc)
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube_3d(img, R_gc, t_gc, K3660, (0.35, 0.05, 0.10))          # sobre la plataforma
    render_cube_3d(img, R_gc, t_gc, K3660, (0.45, -0.10, 0.15), size=0.03)  # rojo, más alto
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    assert len(detect_cubes(hsv, COLORS, CubeParams(), proj)) == 2
    kept = detect_cubes(hsv, COLORS, CubeParams(platform_height=0.09), proj)
    assert len(kept) == 1 and abs(kept[0].position[1] - 0.05) < 0.01


def test_platform_filter_drops_specks_without_distance():
    """Una mancha de 5 px (un cubo a ~3 m, fuera de alcance) no se publica como cubo."""
    R_gc, t_gc = camera_pose_from_urdf(0.07, 0.10, 0.0)
    proj = GroundProjector(K3660, np.zeros(5), R_gc, t_gc)
    img = np.full((480, 640, 3), 140, np.uint8)
    cv2.rectangle(img, (300, 230), (305, 235), BGR['green'], -1)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    loose = detect_cubes(hsv, COLORS, CubeParams(min_area_px=9), proj)
    assert len(loose) == 1 and loose[0].position is None     # sin filtro: se ve, sin posición
    assert detect_cubes(hsv, COLORS, CubeParams(min_area_px=9, platform_height=0.10), proj) == []


def test_cube_cut_by_image_border_is_reported_without_position():
    R_gc, t_gc = camera_pose_from_urdf(0.07, 0.10, 0.0)
    proj = GroundProjector(K3660, np.zeros(5), R_gc, t_gc)
    img = np.full((480, 640, 3), 140, np.uint8)
    render_cube_3d(img, R_gc, t_gc, K3660, (0.25, 0.074, 0.10))        # ~25 % afuera a la izq.
    cubes = detect_cubes(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS, CubeParams(), proj)
    assert len(cubes) == 1 and cubes[0].position is None
    # con el filtro de plataforma, el cortado se sigue publicando (lo usa manipulation)
    cubes = detect_cubes(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS,
                         CubeParams(platform_height=0.09), proj)
    assert len(cubes) == 1 and cubes[0].position is None


# ------------------------------------------------------------------ flechas
CASES = [(30, 1), (60, 2), (100, 3)]


@pytest.mark.parametrize('body_len,klass', CASES)
@pytest.mark.parametrize('rot', [-30, -15, 0, 15, 30, 90, -90, 180])
@pytest.mark.parametrize('scale', [0.8, 1.0, 1.5, 2.5])     # px/mm: ~0.95 a 0.3 m
def test_arrow_class_and_direction(body_len, klass, rot, scale):
    m = np.zeros((480, 640), np.uint8)
    draw_arrow(m, body_len, scale, rot, (320, 240), 255)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    sh = analyze_arrow_contour(max(cs, key=cv2.contourArea), ArrowParams(use_length_class=True))
    assert sh is not None
    assert sh.length_class == klass
    assert direction_from_angle(sh.angle) == direction_from_angle(math.radians(90 + rot))


@pytest.mark.parametrize('body_len,klass', CASES)
@pytest.mark.parametrize('k', [0.08, 0.15])
def test_arrow_under_perspective(body_len, klass, k):
    """Pared vista en diagonal: homografía que comprime un lado de la imagen."""
    m = np.zeros((480, 640), np.uint8)
    draw_arrow(m, body_len, 2.0, 10, (320, 240), 255)
    src = np.float32([[0, 0], [640, 0], [640, 480], [0, 480]])
    dst = np.float32([[0, 0], [640, 480 * k], [640, 480 * (1 - k)], [0, 480]])
    m = cv2.warpPerspective(m, cv2.getPerspectiveTransform(src, dst), (640, 480))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    sh = analyze_arrow_contour(max(cs, key=cv2.contourArea), ArrowParams(use_length_class=True))
    assert sh is not None and sh.length_class == klass


def test_far_arrow_is_discarded_not_misread():
    m = np.zeros((480, 640), np.uint8)
    draw_arrow(m, 100, 0.4, 15, (320, 240), 255)      # ~1.9 m: cuerpo de 4 px
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    assert analyze_arrow_contour(max(cs, key=cv2.contourArea), ArrowParams()) is None


def test_squares_and_blobs_are_not_arrows():
    m = np.zeros((480, 640), np.uint8)
    cv2.rectangle(m, (100, 100), (160, 160), 255, -1)
    cv2.circle(m, (400, 200), 40, 255, -1)
    cv2.fillPoly(m, [np.array([[300, 400], [360, 400], [330, 340]], np.int32)], 255)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    for c in cs:
        assert analyze_arrow_contour(c, ArrowParams()) is None


def test_detect_arrows_in_color_image():
    img = np.full((480, 640, 3), 200, np.uint8)
    draw_arrow(img, 60, 1.5, 90, (170, 240), BGR['green'])     # apunta a la izquierda
    draw_arrow(img, 30, 1.5, -90, (470, 240), BGR['red'])      # apunta a la derecha
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    found = {a.color: a for a in detect_arrows(hsv, COLORS, ArrowParams(use_length_class=True))}
    assert found['green'].direction == LEFT and found['green'].shape.length_class == 2
    assert found['red'].direction == RIGHT and found['red'].shape.length_class == 1


# Los tres tamaños del reglamento final, a distancias reales. Por defecto no se
# clasifica el largo.
@pytest.mark.parametrize('body_len', [30, 60, 100])
@pytest.mark.parametrize('rot', [-25, 0, 25, 90, -90, 180])
@pytest.mark.parametrize('dist', [0.3, 0.5, 0.8])
def test_track_arrows_direction_without_length_class(body_len, rot, dist):
    img = np.full((480, 640, 3), 200, np.uint8)
    draw_arrow(img, body_len, 751e-3 / dist, rot, (320, 240), BGR['red'])   # fx = 751 (OV3660)
    found = detect_arrows(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS, ArrowParams())
    if (body_len + TIP_MM) * 751e-3 / dist > 470:
        # no entra en la imagen (FOV vertical ~36 grados): cortada no se lee,
        # pero nunca se lee mal
        assert all(a.direction == direction_from_angle(math.radians(90 + rot)) for a in found)
        return
    assert len(found) == 1
    a = found[0]
    assert a.direction == direction_from_angle(math.radians(90 + rot))
    assert a.shape.length_class == 0                 # LENGTH_UNKNOWN
    assert a.confidence > 0.6                        # el largo ya no la penaliza


def _realistic_arrow_hsv(body_len, dist, rot, seed, head_w=HEAD_W_MM, head_l=TIP_MM):
    """Flecha roja como la entrega la cámara: antialias, ruido, JPEG y el blur del nodo."""
    ss = 4
    img = np.full((480 * ss, 640 * ss, 3), 190, np.uint8)
    draw_arrow(img, body_len, 751e-3 / dist * ss, rot, (320 * ss, 240 * ss), (35, 35, 190),
               head_w, head_l)
    img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA)
    rng = np.random.default_rng(seed)
    img = np.clip(img + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)
    _, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 30])
    img = cv2.GaussianBlur(cv2.imdecode(buf, cv2.IMREAD_COLOR), (3, 3), 0)
    return cv2.cvtColor(img, cv2.COLOR_BGR2HSV)


@pytest.mark.parametrize('body_len,klass', CASES)
@pytest.mark.parametrize('rot', [-30, 0, 30, 90, 180])
@pytest.mark.parametrize('dist', [0.35, 0.6, 0.9])
def test_official_arrow_after_jpeg(body_len, klass, rot, dist):
    """Flecha oficial (cuerpo fino, punta grande) tal como la entrega la cámara."""
    hsv = _realistic_arrow_hsv(body_len, dist, rot, seed=body_len + rot + 100)
    found = [a for a in detect_arrows(hsv, COLORS, ArrowParams(use_length_class=True))
             if a.color == 'red']
    assert len(found) == 1
    assert found[0].direction == direction_from_angle(math.radians(90 + rot))
    assert found[0].shape.length_class == klass


@pytest.mark.parametrize('body_len', [20, 50, 85])
@pytest.mark.parametrize('rot', [-30, 0, 30, 90, 180])
@pytest.mark.parametrize('dist', [0.35, 0.6, 0.8])
def test_short_head_arrow_direction(body_len, rot, dist):
    """
    Variante con punta corta y angosta (34 x 14 mm, como las primeras impresas).

    Con los parámetros oficiales el sentido se tiene que leer igual: punta
    roma, cuerpo largo y fino. Antes de estimar el eje con el cuerpo, elegir un
    píxel u otro de la punta inclinaba el eje y la flecha larga se descartaba.
    """
    hsv = _realistic_arrow_hsv(body_len, dist, rot, seed=body_len + rot + 107,
                               head_w=34, head_l=14)
    found = [a for a in detect_arrows(hsv, COLORS, ArrowParams()) if a.color == 'red']
    assert len(found) == 1
    assert found[0].direction == direction_from_angle(math.radians(90 + rot))


def test_direction_sectors():
    assert direction_from_angle(math.radians(90 + 30)) == FORWARD
    assert direction_from_angle(math.radians(180 - 30)) == LEFT
    assert direction_from_angle(math.radians(-90 + 25)) == BACK
    assert direction_from_angle(math.radians(29)) == RIGHT


# ------------------------------------------------------------------ filtro temporal
def _frame(with_arrow, body_len=60):
    img = np.full((480, 640, 3), 200, np.uint8)
    if with_arrow:
        draw_arrow(img, body_len, 1.5, 90, (320, 240), BGR['blue'])
    return detect_arrows(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS, ArrowParams())


def test_tracker_needs_k_of_n():
    tr = ArrowTracker(TrackerParams(window=5, min_hits=3))
    assert tr.update(_frame(True)) == []
    assert tr.update(_frame(True)) == []
    out = tr.update(_frame(True))
    assert len(out) == 1 and out[0].direction == LEFT and out[0].length_class == 0


def test_tracker_survives_track_with_empty_window():
    """Regresión: flecha vista, 5 cuadros sin verla y vuelve a aparecer."""
    tr = ArrowTracker(TrackerParams(window=5, min_hits=3, max_missed=5))
    tr.update(_frame(True))
    for _ in range(5):
        assert tr.update(_frame(False)) == []
    assert tr.update(_frame(True)) == []                # pista nueva, no confirmada
    tr.update(_frame(True))
    assert len(tr.update(_frame(True))) == 1


def test_tracker_ignores_single_glitch():
    tr = ArrowTracker(TrackerParams(window=5, min_hits=3))
    outs = [tr.update(_frame(f)) for f in (True, False, False, True, False)]
    assert all(o == [] for o in outs)


# ------------------------------------------------------- distancia a la flecha
def render_arrow_on_wall(img, R_gc, t_gc, Kc, origin, wall_yaw_deg, roll_deg, body_len,
                         color=(30, 30, 200)):
    """
    Flecha oficial pegada en una pared vertical, proyectada con perspectiva exacta.

    origin: punto de la pared (frame del piso) donde queda el baricentro de la punta.
    wall_yaw_deg: 0 = pared de frente a la cámara; >0 = vista oblicua (incidencia).
    roll_deg: giro de la flecha en la pared (0 = apunta arriba, 90 = a la izquierda
    vista de frente, -90 = a la derecha). Devuelve el baricentro (= origin).
    """
    P = arrow_polygon_mm(body_len) / 1000.0
    P[:, 1] -= (body_len + TIP_MM / 3.0) / 1000.0        # baricentro de la punta en (0, 0)
    r = math.radians(roll_deg)
    rot = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
    P = P @ rot.T
    th = math.radians(wall_yaw_deg)
    h = np.array([-math.sin(th), math.cos(th), 0.0])     # horizontal sobre la pared (izquierda)
    z = np.array([0.0, 0.0, 1.0])
    pts = np.asarray(origin) + np.outer(-P[:, 0], h) + np.outer(P[:, 1], z)
    pc = (R_gc.T @ (pts - t_gc).T).T
    uv = (Kc @ pc.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    cv2.fillPoly(img, [np.round(uv).astype(np.int32)], color)
    return np.asarray(origin)


@pytest.mark.parametrize('dist', [0.25, 0.5, 0.8])
@pytest.mark.parametrize('incidence', [0, 25, 40])
@pytest.mark.parametrize('roll', [90, -90, 0, 30])
@pytest.mark.parametrize('pitch', [0.05, 0.35])
@pytest.mark.parametrize('body_len', [30, 100])
def test_arrow_distance_from_head_size(dist, incidence, roll, pitch, body_len):
    # Solo medidas verticales: no las achica ver la pared oblicua, ni importa la
    # inclinación de la cámara, ni el largo del cuerpo (que es lo que varía).
    R_gc, t_gc = camera_pose_from_urdf(0.07, 0.11, pitch, base_height=0.033)
    proj = GroundProjector(K3660, np.zeros(5), R_gc, t_gc)
    y_off = 0.3 * dist * math.tan(math.radians(incidence) / 2)
    origin = np.array([t_gc[0] + dist, y_off, 0.08])
    img = np.full((480, 640, 3), 140, np.uint8)
    render_arrow_on_wall(img, R_gc, t_gc, K3660, origin, incidence, roll, body_len)
    ys, xs = np.nonzero(img[:, :, 2] == 200)
    if ys.max() >= 478 or ys.min() <= 1 or xs.min() <= 1 or xs.max() >= 638:
        return                                    # cortada por el borde: no aplica
    found = detect_arrows(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), COLORS, ArrowParams())
    assert len(found) == 1
    s = found[0].shape
    assert s.head_ok
    keep = 1.0 - s.head_frac
    p = proj.from_arrow_head(s.head_apex, s.head_left, s.head_right,
                             width=0.070 * keep, length=0.050 * keep)
    assert p is not None
    d_true = math.hypot(origin[0] - t_gc[0], origin[1] - t_gc[1])
    d_est = math.hypot(p[0] - t_gc[0], p[1] - t_gc[1])
    # navegación tolera hasta media celda (20 cm); en la simulación el error es
    # de -2 % a 0.3 m y -5 % a 0.9 m (el borde rasterizado queda ~1 px afuera)
    assert abs(d_est - d_true) < 0.08 * d_true + 0.005
    assert abs(p[1] - origin[1]) < 0.03


def _yolo_dets(kind, color, box, kpt_vis):
    from caid_perception.yolo_detector import YoloDet
    x1, y1, x2, y2 = box
    kpts = np.array([[x1 + 2.0, (y1 + y2) / 2.0, kpt_vis], [x2 - 2.0, (y1 + y2) / 2.0, kpt_vis]])
    return [YoloDet(kind, color, 0.6, x1, y1, x2, y2, kpts)]


def test_yolo_far_arrow_is_kept_with_unknown_direction():
    # Flecha lejana: sin forma medible (imagen vacía) y puntos clave casi invisibles.
    # Antes se descartaba; ahora sale con sentido UNKNOWN (la misión toma el color).
    from caid_perception.arrows import UNKNOWN
    from caid_perception.colors import colors_from_flat, flatten
    from caid_perception.yolo_detector import HybridParams, KptTipVote, yolo_arrows
    colors = colors_from_flat(['red'], {'red': flatten(DEFAULT_COLORS['red'])})
    hsv = np.zeros((480, 640, 3), np.uint8)
    out = yolo_arrows(_yolo_dets('arrow', 'red', (300, 200, 330, 215), 0.05), hsv, colors,
                      ArrowParams(), HybridParams(), KptTipVote())
    assert len(out) == 1 and out[0].direction == UNKNOWN and out[0].color == 'red'


def test_yolo_cube_without_platform_filter_and_cut_at_bottom():
    from caid_perception.colors import colors_from_flat, flatten
    from caid_perception.yolo_detector import HybridParams, yolo_cubes
    colors = colors_from_flat(['red'], {'red': flatten(DEFAULT_COLORS['red'])})
    hsv = np.zeros((480, 640, 3), np.uint8)
    K = np.array([[750.0, 0, 320], [0, 750.0, 240], [0, 0, 1]])
    R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)      # cámara horizontal
    proj = GroundProjector(K, np.zeros(5), R, np.array([0.07, 0.0, 0.143]), max_range=4.0)
    p = CubeParams()
    p.cube_size, p.platform_height = 0.02, -1.0
    # cubo en el piso (no en la plataforma): sin filtro de altura, se publica con posición
    out = yolo_cubes(_yolo_dets('cube', 'red', (310, 300, 330, 320), 0.9), hsv, colors, p, proj,
                     HybridParams())
    assert len(out) == 1 and out[0].position is not None
    # cortado por el borde de abajo (muy cerca): se publica igual, sin posición
    out = yolo_cubes(_yolo_dets('cube', 'red', (300, 440, 340, 480), 0.9), hsv, colors, p, proj,
                     HybridParams())
    assert len(out) == 1 and out[0].position is None


def test_yolo_basket_is_split_in_its_color_zones():
    from caid_perception.colors import colors_from_flat
    from caid_perception.yolo_detector import CLASS_MAP, yolo_deposits, YoloDet
    assert CLASS_MAP['caja'] == ('basket', '')          # el modelo nuevo no rompe
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    img = np.full((240, 400, 3), 200, np.uint8)        # fondo gris claro
    # tira azul | verde | rojo (BGR), como el canasto de la pista
    img[100:180, 40:140] = (200, 40, 20)
    img[100:180, 140:240] = (30, 160, 30)
    img[100:180, 240:340] = (30, 30, 200)
    img[20:60, 300:380] = (200, 200, 200)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    k = np.zeros((2, 3))
    dets = [YoloDet('basket', '', 0.9, 30, 90, 350, 190, k),
            YoloDet('basket', '', 0.6, 300, 20, 380, 60, k),        # gris: sin zonas
            YoloDet('cube', 'red', 0.9, 60, 120, 70, 130, k)]       # no es canasto
    deps = yolo_deposits(dets, hsv, colors)
    zones = {d.color: d for d in deps}
    assert set(zones) == {'red', 'green', 'blue', ''}
    assert zones['blue'].u < zones['green'].u < zones['red'].u   # en orden, cada una su parte
    assert abs(zones['green'].u - 140) <= 4 and abs(zones['green'].w - 100) <= 8
    assert zones['red'].deposit_id == 1 and zones['blue'].deposit_id == 3
    assert zones[''].deposit_id == 0


def test_basket_on_the_floor_thin_strip_still_splits():
    # desde el robot, en el piso: la tira es finita y el recuadro de YOLO incluye piso
    from caid_perception.colors import colors_from_flat
    from caid_perception.yolo_detector import yolo_deposits, YoloDet
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    img = np.full((240, 400, 3), 170, np.uint8)
    img[150:165, 60:150] = (200, 40, 20)
    img[150:165, 150:240] = (30, 160, 30)
    img[150:165, 240:330] = (30, 30, 200)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    det = YoloDet('basket', '', 0.7, 50, 80, 340, 230, np.zeros((2, 3)))   # 150 px de alto
    assert {d.color for d in yolo_deposits([det], hsv, colors)} == {'red', 'green', 'blue'}


def test_basket_seen_as_a_big_cube_becomes_a_basket():
    # 4/12: el canasto en el piso salía como un cubo grande (y no como canasto)
    from caid_perception.colors import colors_from_flat
    from caid_perception.yolo_detector import baskets_from_cubes, yolo_deposits, YoloDet
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    img = np.full((240, 400, 3), 170, np.uint8)
    img[150:180, 60:150] = (200, 40, 20)
    img[150:180, 150:240] = (30, 160, 30)
    img[150:180, 240:330] = (30, 30, 200)
    img[40:80, 20:60] = (30, 30, 200)                  # un cubo rojo de verdad
    img[200:240, 350:390] = (30, 160, 30)              # cubo verde cortado abajo (cerca)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    k = np.zeros((2, 3))
    big = YoloDet('cube', 'green', 0.8, 55, 140, 335, 190, k)     # el canasto como "cubo"
    two = YoloDet('cube', 'blue', 0.6, 100, 145, 200, 185, k)      # medio canasto: 2 colores
    real = YoloDet('cube', 'red', 0.9, 18, 38, 62, 82, k)
    cut = YoloDet('cube', 'green', 0.9, 340, 215, 395, 240, k)     # ancho porque está cortado
    out = baskets_from_cubes([big, two, real, cut], hsv, colors)
    assert [d.kind for d in out] == ['basket', 'basket', 'cube', 'cube']
    assert {d.color for d in yolo_deposits(out[:1], hsv, colors)} == {'red', 'green', 'blue'}


def test_cube_inside_a_yolo_basket_is_dropped():
    from caid_perception.colors import colors_from_flat
    from caid_perception.yolo_detector import baskets_from_cubes, YoloDet
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    hsv = cv2.cvtColor(np.full((240, 400, 3), 170, np.uint8), cv2.COLOR_BGR2HSV)
    k = np.zeros((2, 3))
    basket = YoloDet('basket', '', 0.8, 50, 100, 350, 200, k)
    inside = YoloDet('cube', 'red', 0.7, 250, 120, 300, 170, k)
    assert [d.kind for d in baskets_from_cubes([basket, inside], hsv, colors)] == ['basket']


def test_strip_fallback_finds_the_basket_without_yolo():
    from caid_perception.colors import colors_from_flat
    from caid_perception.deposits import detect_strip_deposits
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    img = np.full((240, 400, 3), 170, np.uint8)
    img[150:170, 60:150] = (200, 40, 20)               # tira finita en el piso
    img[150:170, 150:240] = (30, 160, 30)
    img[150:170, 240:330] = (30, 30, 200)
    img[30:80, 20:70] = (30, 30, 200)                  # cubo rojo suelto: no es canasto
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    deps = detect_strip_deposits(hsv, colors)
    assert sorted(d.color for d in deps) == ['blue', 'green', 'red']
    assert all(d.v >= 140 for d in deps)               # el cubo de arriba no entra
    assert [d.deposit_id for d in sorted(deps, key=lambda d: d.u)] == [3, 2, 1]


def test_strip_fallback_ignores_single_color_and_known_arrows():
    from caid_perception.colors import colors_from_flat
    from caid_perception.deposits import detect_strip_deposits
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    img = np.full((240, 400, 3), 170, np.uint8)
    img[100:140, 50:120] = (30, 30, 200)               # flecha roja
    img[100:140, 125:195] = (30, 160, 30)              # flecha verde pegada
    img[180:200, 250:390] = (200, 40, 20)              # mancha azul sola
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    arrows = [(48, 98, 74, 44), (123, 98, 74, 44)]
    assert detect_strip_deposits(hsv, colors, exclude=arrows) == []


def test_three_cubes_together_are_the_deposit():
    # 9/12: YOLO ve el canasto como tres cubos (azul, verde, rojo) uno al lado del otro
    from caid_perception.colors import colors_from_flat
    from caid_perception.yolo_detector import cube_groups_to_baskets, yolo_deposits, YoloDet
    colors = colors_from_flat(['red', 'green', 'blue'], {})
    hsv = cv2.cvtColor(np.full((240, 400, 3), 170, np.uint8), cv2.COLOR_BGR2HSV)
    k = np.zeros((2, 3))
    group = [YoloDet('cube', 'blue', 0.6, 60, 150, 140, 175, k),
             YoloDet('cube', 'green', 0.5, 150, 152, 235, 176, k),
             YoloDet('cube', 'red', 0.7, 245, 149, 330, 174, k)]
    lone = YoloDet('cube', 'red', 0.9, 20, 30, 60, 70, k)          # cubo de verdad, lejos
    out = cube_groups_to_baskets(group + [lone])
    assert [d.kind for d in out] == ['basket', 'basket', 'basket', 'cube']
    deps = sorted(yolo_deposits(out, hsv, colors), key=lambda d: d.u)
    assert [d.deposit_id for d in deps] == [3, 2, 1]                 # azul, verde, rojo


def test_two_cubes_or_far_apart_cubes_are_not_the_deposit():
    from caid_perception.yolo_detector import cube_groups_to_baskets, YoloDet
    k = np.zeros((2, 3))
    two = [YoloDet('cube', 'blue', 0.6, 60, 150, 140, 175, k),
           YoloDet('cube', 'green', 0.5, 150, 150, 235, 175, k)]
    assert all(d.kind == 'cube' for d in cube_groups_to_baskets(two))
    apart = two + [YoloDet('cube', 'red', 0.7, 300, 20, 340, 60, k)]  # otra altura
    assert all(d.kind == 'cube' for d in cube_groups_to_baskets(apart))
    assert cube_groups_to_baskets(two, min_colors=2)[0].kind == 'basket'


def test_cube_as_wide_as_a_basket_zone_is_the_deposit():
    # 9/12: cubo 2 cm, zona del canasto 11.3 cm. Un "cubo" que en el piso mide más
    # de 6 cm es una zona del canasto aunque no se vean los tres colores juntos
    from caid_perception.yolo_detector import big_cubes_to_baskets, YoloDet

    class Proj:                                   # 1 mm por píxel
        def metric_width(self, ul, ur, v, z0=0.0):
            return (ur - ul) * 0.001

    k = np.zeros((2, 3))
    zone = YoloDet('cube', 'green', 0.6, 100, 100, 213, 194, k)    # 11.3 cm
    cube = YoloDet('cube', 'red', 0.9, 20, 200, 40, 220, k)        # 2 cm
    cut = YoloDet('cube', 'blue', 0.9, 200, 150, 320, 240, k)      # tocando el borde
    out = big_cubes_to_baskets([zone, cube, cut], Proj(), 0.06, img_h=240)
    assert [d.kind for d in out] == ['basket', 'cube', 'cube']
    assert out[0].color == 'green'
    assert big_cubes_to_baskets([zone], None)[0].kind == 'cube'    # sin TF no se mide
    assert big_cubes_to_baskets([zone], Proj(), 0.0)[0].kind == 'cube'   # apagado


# ---------------------------------------------------------------- canasto: zona que falta
def _zone(color, u, conf=0.86, pos=None, w=80, v=640, h=90):
    from caid_perception.deposits import DEPOSIT_ID, DepositCandidate
    cc = {c.name: c for c in COLORS}[color]
    p = None if pos is None else np.array(pos, float)
    return DepositCandidate(color, cc.color_id, DEPOSIT_ID[cc.color_id], u, v, w, h,
                            float(w * h), conf, p)


def test_complete_strip_adds_dark_blue_next_to_green():
    """10/12: la cámara ve verde y rojo; el azul (casi gris) va a la izquierda del verde."""
    from caid_perception.deposits import complete_strip
    deps = [_zone('green', 555, pos=(1.15, 0.01, 0.0)),
            _zone('red', 640, pos=(1.15, -0.10, 0.0))]
    out = complete_strip(deps, COLORS, img_w=1280)
    blue = [d for d in out if d.color == 'blue']
    assert len(out) == 3 and len(blue) == 1
    b = blue[0]
    assert b.deposit_id == 3
    assert abs((b.u + b.w / 2) - (555 + 40 - 85)) <= 1        # un paso a la izquierda
    assert np.allclose(b.position, [1.15, 0.12, 0.0])
    assert b.confidence == pytest.approx(0.43)


def test_complete_strip_seen_from_behind_and_middle_zone():
    from caid_perception.deposits import complete_strip
    # desde atrás el orden se invierte (rojo | verde): el azul queda a la derecha del verde
    out = complete_strip([_zone('red', 100), _zone('green', 185)], COLORS, img_w=1280)
    b = [d for d in out if d.color == 'blue'][0]
    assert b.u + b.w / 2 == pytest.approx(185 + 40 + 85, abs=1)
    # falta la del medio: entre las puntas
    out = complete_strip([_zone('blue', 100), _zone('red', 270)], COLORS)
    g = [d for d in out if d.color == 'green'][0]
    assert g.u + g.w / 2 == pytest.approx(225, abs=1)


def test_complete_strip_leaves_unclear_cases_alone():
    from caid_perception.deposits import complete_strip
    one = [_zone('green', 300)]
    assert complete_strip(one, COLORS) == one                           # una sola zona
    far = [_zone('green', 100), _zone('red', 600)]
    assert complete_strip(far, COLORS) == far                           # no son vecinas
    rep = [_zone('green', 100), _zone('red', 185), _zone('red', 600)]
    assert complete_strip(rep, COLORS) == rep                           # dos rojos
    edge = [_zone('green', 10), _zone('red', 95)]
    assert complete_strip(edge, COLORS, img_w=1280) == edge             # fuera de la imagen
    full = [_zone('blue', 15), _zone('green', 100), _zone('red', 185)]
    assert complete_strip(full, COLORS) == full                         # ya están las tres


def _plain(u, conf=0.4, v=640, w=250, h=90):
    from caid_perception.deposits import DepositCandidate
    return DepositCandidate('', 0, 0, u, v, w, h, float(w * h), conf, None)


def test_one_basket_drops_floor_reflection_and_extra_box():
    """10/12: un "CANASTO ?" de más y el reflejo en el piso (otra tira más abajo)."""
    from caid_perception.deposits import one_basket
    real = [_zone('green', 555, v=640), _zone('red', 640, v=640)]
    mirror = [_zone('green', 555, v=740, conf=0.9), _zone('red', 640, v=740, conf=0.9)]
    out = one_basket(real + mirror + [_plain(600)])
    assert [(d.color, d.v) for d in out] == [('green', 640), ('red', 640)]


def test_one_basket_prefers_more_colors_and_keeps_lone_whole_box():
    from caid_perception.deposits import one_basket
    two = [_zone('green', 555, v=500), _zone('red', 640, v=500)]
    three = [_zone('blue', 470, v=700), _zone('green', 555, v=700), _zone('red', 640, v=700)]
    assert [d.color for d in one_basket(two + three)] == ['blue', 'green', 'red']
    lone = [_plain(100, conf=0.3), _plain(600, conf=0.5)]
    assert one_basket(lone) == [lone[1]]


def test_whole_basket_spans_zones_and_sits_in_the_middle():
    from caid_perception.deposits import whole_basket
    deps = [_zone('blue', 470, pos=(0.59, 0.10, 0.0)), _zone('green', 555, pos=(0.59, 0.0, 0.0)),
            _zone('red', 640, pos=(0.59, -0.10, 0.0))]
    out = whole_basket(deps)
    whole = [d for d in out if not d.color]
    assert len(out) == 4 and len(whole) == 1
    w = whole[0]
    assert (w.u, w.u + w.w, w.deposit_id) == (470, 720, 0)
    assert np.allclose(w.position, [0.59, 0.0, 0.0])
