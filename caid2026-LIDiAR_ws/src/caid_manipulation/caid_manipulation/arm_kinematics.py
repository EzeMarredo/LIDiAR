"""
Cinemática del brazo 3GDL del Armadillo (sin dependencias de ROS).

Convención de ángulos (rad):
  base     -> 0 mira hacia +x del frame del brazo, positivo hacia +y
  shoulder -> medido desde la horizontal, positivo hacia arriba
  elbow    -> relativo al link 1 (0 = brazo estirado)
"""

from dataclasses import dataclass
import math


class IKError(ValueError):
    """Punto inalcanzable o fuera de los límites de un servo."""


@dataclass
class ArmGeometry:
    shoulder_height: float  # altura del eje del hombro sobre el frame del brazo [m]
    shoulder_offset: float  # distancia horizontal eje de base -> eje de hombro [m]
    l1: float               # hombro -> codo [m]
    l2: float               # codo -> punto de agarre de la pinza [m]


@dataclass
class ServoCalib:
    offset_deg: float  # grados de servo cuando la articulación está en 0 rad
    sign: float        # +1 o -1 según el sentido de montaje
    min_deg: float
    max_deg: float


def inverse_kinematics(geo, x, y, z, elbow_up=True):
    """Devuelve (base, shoulder, elbow) en rad para llevar la pinza a (x, y, z)."""
    base = math.atan2(y, x)
    r = math.hypot(x, y) - geo.shoulder_offset
    h = z - geo.shoulder_height

    d = (r * r + h * h - geo.l1 ** 2 - geo.l2 ** 2) / (2.0 * geo.l1 * geo.l2)
    if abs(d) > 1.0:
        raise IKError(f'punto fuera de alcance (r={r:.3f} m, h={h:.3f} m)')

    elbow = math.acos(d)
    if elbow_up:
        elbow = -elbow
    shoulder = math.atan2(h, r) - math.atan2(
        geo.l2 * math.sin(elbow), geo.l1 + geo.l2 * math.cos(elbow))
    return base, shoulder, elbow


def forward_kinematics(geo, base, shoulder, elbow):
    """Devuelve (x, y, z) de la pinza para los ángulos dados."""
    r = geo.l1 * math.cos(shoulder) + geo.l2 * math.cos(shoulder + elbow)
    h = geo.l1 * math.sin(shoulder) + geo.l2 * math.sin(shoulder + elbow)
    rr = r + geo.shoulder_offset
    return rr * math.cos(base), rr * math.sin(base), h + geo.shoulder_height


def joint_to_servo(angle_rad, cal):
    """Convierte un ángulo articular a grados de servo. Falla en vez de saturar."""
    deg = cal.offset_deg + cal.sign * math.degrees(angle_rad)
    if not cal.min_deg <= deg <= cal.max_deg:
        raise IKError(
            f'servo fuera de rango: {deg:.1f} (límites {cal.min_deg}-{cal.max_deg})')
    return deg
