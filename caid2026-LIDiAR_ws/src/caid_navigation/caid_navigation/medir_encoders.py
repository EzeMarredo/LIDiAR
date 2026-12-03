"""
Medir los encoders contra el ultrasónico frontal.

Uso (con el robot conectado, el agente micro-ROS corriendo y SIN navegación ni misión):

    ros2 run caid_navigation medir_encoders

Poner el robot derecho frente a una pared lisa, a ~1 m. Manejarlo con el teleop en línea
recta hacia la pared hasta ~15 cm y de vuelta hacia atrás, unas 3 veces, sin girar.
Ctrl+C para terminar: muestra, para cada rueda, cuántos metros avanza por ranura del
disco y lo compara con lo que supone el firmware.

Cómo mide: en cada tramo recto (giro del IMU casi cero, frontal entre 0.12 y 1.2 m)
compara el cambio de la distancia a la pared con las ranuras que contó cada rueda.
Ajusta una recta (metros = k * ranuras) con todos los tramos: k es metros por ranura.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Int32MultiArray

NAMES = ('FL', 'FR', 'RL', 'RR')
PULSES_PER_SLOT = (1.0, 1.0, 2.0, 1.0)      # ENC_PULSES_PER_SLOT del firmware
WHEEL_D = 0.065                             # WHEEL_DIAMETER_M
PPR = 20                                    # ranuras del disco
NOMINAL = math.pi * WHEEL_D / PPR           # m por ranura que supone el firmware
FRONT_MIN, FRONT_MAX = 0.12, 1.20
GZ_MAX = 0.15                               # rad/s: más que esto es girar
STEP = 0.5                                  # s por muestra


class EncoderMeter(Node):

    def __init__(self):
        super().__init__('medir_encoders')
        q = qos_profile_sensor_data
        self.front = None
        self.gz = 0.0
        self.ticks = None
        self.prev = None                    # (front, ticks) de la muestra anterior
        self.samples = []                   # (d_front, [ranuras por rueda])
        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us, q)
        self.create_subscription(Imu, '/imu', self._on_imu, q)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self._on_ticks, q)
        self.create_timer(STEP, self._sample)
        self.get_logger().info('midiendo: acercá y alejá el robot de la pared en línea '
                               'recta; Ctrl+C para ver el resultado')

    def _on_us(self, m):
        f = float(m.data[0]) if len(m.data) else -1.0
        self.front = f if f > 0.0 else None

    def _on_imu(self, m):
        self.gz = float(m.angular_velocity.z)

    def _on_ticks(self, m):
        self.ticks = list(m.data)

    def _sample(self):
        f, tk = self.front, self.ticks
        ok = (f is not None and tk is not None and FRONT_MIN < f < FRONT_MAX
              and abs(self.gz) < GZ_MAX)
        if not ok:
            self.prev = None
            return
        if self.prev is not None:
            f0, t0 = self.prev
            slots = [(tk[i] - t0[i]) / PULSES_PER_SLOT[i] for i in range(4)]
            df = abs(f - f0)
            if df > 0.01 and max(slots) > 0:     # se movió
                self.samples.append((df, slots))
        self.prev = (f, tk)

    def report(self):
        if len(self.samples) < 5:
            print(f'\nmuy pocos tramos rectos ({len(self.samples)}): acercá y alejá el '
                  f'robot de la pared varias veces, sin girar')
            return
        total = sum(df for df, _ in self.samples)
        print(f'\n{len(self.samples)} tramos rectos, {total:.2f} m recorridos según el '
              f'ultrasónico frontal\n')
        print(f'{"rueda":>5} {"ranuras":>8} {"m/ranura":>9} {"vs firmware":>12}')
        ks = {}
        for i, name in enumerate(NAMES):
            n = sum(s[i] for _, s in self.samples)
            if n < 10:
                print(f'{name:>5} {n:8.0f} {"—":>9} {"no cuenta":>12}')
                continue
            # recta por el origen: k = sum(df * n) / sum(n^2)
            num = sum(df * s[i] for df, s in self.samples)
            den = sum(s[i] * s[i] for _, s in self.samples)
            k = num / den
            ks[name] = k
            print(f'{name:>5} {n:8.0f} {k:9.4f} {k / NOMINAL:11.2f}x')
        if not ks:
            return
        print(f'\nel firmware supone {NOMINAL:.4f} m por ranura (rueda de {WHEEL_D * 100:.1f} '
              f'cm, {PPR} ranuras)')
        used = [ks[n] for n in ('FR', 'RL', 'RR') if n in ks]
        if used:
            scale = sum(used) / len(used) / NOMINAL
            print(f'odom.encoder_scale sugerido (caid_params.yaml): {scale:.2f}')
        for name, k in ks.items():
            r = k / NOMINAL
            if abs(r - 1.0) > 0.25:
                pps = PULSES_PER_SLOT[NAMES.index(name)] / r
                print(f'  {name}: cuenta {1 / r:.2f} veces lo esperado -> '
                      f'ENC_PULSES_PER_SLOT de {name} ~ {pps:.1f} (config.h)')


def main():
    rclpy.init()
    node = EncoderMeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.report()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
