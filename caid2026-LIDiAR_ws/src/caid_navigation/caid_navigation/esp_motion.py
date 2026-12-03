"""
Control de movimiento de la ESP32 (firmware esp32_main/main/motion.c), en Python.

Es una copia línea por línea del lazo del firmware para que el simulador
(sim_robot) y los tests de lazo cerrado prueben lo mismo que corre en el robot.
Si se cambia motion.c, cambiar acá (y al revés).

Protocolo (ver motion.h):
  /motion/cmd   [seq, modo, ...]   STOP 0 | VEL 1 [v, w] | FWD 2 [v, rumbo, front_stop, flags]
                                   TURN 3 [-, rumbo, sentido]
                                   APPROACH 4 [objetivo, mínimo, máximo] (frontal, m)
                                   PARAMS 9 [p0, p1, ...]
  /motion/state [seq, modo, estado, error de rumbo, desvío lateral, giro medido,
                 giro mandado, paquetes de parámetros recibidos,
                 avance m, velocidad m/s, x, y, ruedas en uso]   (odometría: odom.c)
"""

import math

STOP, VEL, FWD, TURN, APPROACH, PARAMS = 0, 1, 2, 3, 4, 9
ST_IDLE, ST_RUNNING, ST_DONE, ST_STALLED, ST_FRONT, ST_TIMEOUT, ST_NO_IMU = range(7)
FLAG_LATERAL, FLAG_ALIGN = 1, 2

# orden de los parámetros en el paquete PARAMS (= enum P_* de motion.c) y valores por
# defecto (= MOT_* de config.h)
PARAMS_DEFAULT = (
    ('k_heading', 4.0), ('k_lateral', 6.0), ('max_correction_deg', 12.0),
    ('dead_zone', 0.01), ('center_wall', 0.40), ('side_target', 0.20),
    ('align_rate', 0.15), ('align_max_error', 0.03), ('w_max', 1.0),
    ('rate_kp', 0.6), ('rate_ki', 3.0), ('rate_i_max', 3.0), ('fwd_ff', 1.5),
    ('turn_ff', 1.5), ('fwd_diff_max', 0.9), ('turn_kp', 3.0), ('turn_w_max', 2.0),
    ('turn_w_min', 0.6), ('turn_tol_deg', 2.0), ('turn_stop_lead', 0.10),
    ('front_k', 1.5), ('front_v_min', 0.05),
)
PARAM_NAMES = [n for n, _ in PARAMS_DEFAULT]

CMD_TIMEOUT = 0.3            # /cmd_vel
MOTION_CMD_TIMEOUT = 0.7     # /motion/cmd
FRONT_STOP_SAFETY = 0.05     # FRONT_STOP_CM
STALL_RATE, STALL_TIME = 0.15, 1.5
# acercamiento a pulsos (= MOT_CREEP_* de config.h); potencia como fracción de 1023
MIN_DUTY, MAX_DUTY = 600, 1023
CREEP_PULSE, CREEP_MIN, CREEP_MAX = 0.060, 0.020, 0.250
CREEP_WAIT_CYCLES, CREEP_STEP_DUTY, CREEP_STUCK = 3, 60, 8
# avance lento con encoders (= MOT_BOOST_* de config.h)
BOOST_LOW, BOOST_HIGH, BOOST_RATE, BOOST_MAX = 0.5, 1.5, 0.15, 0.20


# odometría con encoders (= odom.c y config.h)
M_PER_TICK = math.pi * 0.065 / 20
ENC_USE_MASK = 0x0E
PULSES_PER_SLOT = (1.0, 1.0, 2.0, 1.0)     # el trasero izquierdo cuenta el doble
HEALTH_TICKS, HEALTH_MAX, ONE_SIDE_MAX_GZ = 30, 1.4, 0.5
FL, FR, RL, RR = range(4)


class EspOdom:
    """Odometría con encoders de la ESP (= odom.c)."""

    def __init__(self, use_mask=ENC_USE_MASK, pulses_per_slot=PULSES_PER_SLOT):
        self.use = use_mask
        self.pps = pulses_per_slot
        self.prev = None
        self.win = [0] * 4
        self.healthy = use_mask
        self.dist = self.v = self.x = self.y = 0.0
        self.mask = 0

    def _check(self):
        idx = [i for i in range(4) if self.use & (1 << i)]
        if not idx or max(self.win[i] for i in idx) < HEALTH_TICKS:
            return

        def agree(a, b):
            return a > 0 and b > 0 and max(a, b) / min(a, b) <= HEALTH_MAX
        ok = 0
        for i in idx:
            good = (len(idx) == 1 and self.win[i] > 0) or any(
                agree(self.win[i], self.win[j]) for j in idx if j != i)
            if good:
                ok |= 1 << i
        self.healthy = ok
        self.win = [0] * 4

    def _side(self, d, a, b):
        v = [d[i] for i in (a, b) if self.healthy & (1 << i)]
        return sum(v) / len(v) if v else None

    def update(self, ticks, yaw, yaw_ok, gz, dt):
        if ticks is None:
            return
        if self.prev is None:
            self.prev = list(ticks)
            return
        d = [(ticks[i] - self.prev[i]) / self.pps[i] for i in range(4)]
        self.prev = list(ticks)
        turning = abs(gz) >= ONE_SIDE_MAX_GZ      # girando patinan distinto: no se evalúa
        if turning:
            self.win = [0] * 4
        else:
            for i in range(4):
                self.win[i] += abs(d[i])
            self._check()
        left, right = self._side(d, FL, RL), self._side(d, FR, RR)
        if left is not None and right is not None:
            k = 0.5 * (left + right)
        elif left is not None or right is not None:
            k = (left if left is not None else right) if abs(gz) < ONE_SIDE_MAX_GZ else 0.0
        else:
            k = 0.0
        ds = k * M_PER_TICK
        self.dist += ds
        if yaw_ok:
            self.x += ds * math.cos(yaw)
            self.y += ds * math.sin(yaw)
        self.v += (dt / 0.2) * ((ds / dt if dt > 0 else 0.0) - self.v)
        self.mask = self.healthy if (left is not None or right is not None) else 0

    def fields(self):
        return [self.dist, self.v, self.x, self.y, float(self.mask)]


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


class EspMotion:
    """Estado del lazo de la ESP. step() devuelve (v, w) para motors_set_twist."""

    def __init__(self, wheel_base=0.15, max_wheel_speed=0.29):
        self.wb = wheel_base
        self.v_max = max_wheel_speed
        self.w_turn_lim = 2.0 * max_wheel_speed / wheel_base
        self.p = dict(PARAMS_DEFAULT)
        self.params_rx = 0
        self.cmd = {'seq': -2.0, 'mode': STOP, 'v': 0.0, 'w': 0.0, 'yaw_ref': 0.0,
                    'front_stop': 0.0, 'dir': 0.0, 'flags': 0, 'from_cmd_vel': False,
                    't': -1e9}
        self.count = self.last_count = 0
        self.active_mode, self.active_seq = STOP, -2.0
        self.status = ST_IDLE
        self.integ = 0.0
        self.fwd_sign = 0.0
        self.boost = 0.0
        self.front_hold = False
        self.yaw_c = self.yaw_prev = None
        self.turn_target, self.turn_sign, self.turn_moved = 0.0, 1.0, 0.0
        self.timed_out = False
        self.state = [0.0] * 13
        self.creep = None
        self.odom = EspOdom()

    # ---------- entradas ----------
    def set_twist(self, v, w, t):
        self.cmd.update(mode=VEL, seq=-1.0, v=v, w=w, from_cmd_vel=True, t=t)
        self.count += 1

    def command(self, d, t):
        if len(d) < 2:
            return
        mode = int(round(d[1]))
        if mode == PARAMS:
            for name, val in zip(PARAM_NAMES, d[2:]):
                if math.isfinite(val):
                    self.p[name] = float(val)
            self.params_rx += 1
            return
        if mode not in (STOP, VEL, FWD, TURN, APPROACH):
            return
        x = [float(v) if math.isfinite(v) else 0.0 for v in list(d[:6])] + [0.0] * 6
        self.cmd.update(seq=x[0], mode=mode, v=x[2], w=x[3] if mode == VEL else 0.0,
                        yaw_ref=x[3], front_stop=x[4], dir=x[4], flags=int(round(x[5])),
                        from_cmd_vel=False, t=t)
        self.count += 1

    # ---------- lazo ----------
    def _lateral(self, left, r):
        p = self.p
        lw = left is not None and left < p['center_wall']
        rw = r is not None and r < p['center_wall']
        if lw and rw:
            return (left - r) / 2.0, True
        if lw:
            return left - p['side_target'], False
        if rw:
            return p['side_target'] - r, False
        return None, False

    def _rate_pi(self, ff, w_des, gz, lim, dt):
        p = self.p
        e = w_des - gz
        integ = clamp(self.integ + p['rate_ki'] * e * dt, -p['rate_i_max'], p['rate_i_max'])
        out = ff * w_des + p['rate_kp'] * e + integ
        if not (abs(out) > lim and e * out > 0.0):
            self.integ = integ
        return clamp(out, -lim, lim)

    def step(self, t, dt, imu, us, adjust_yaw=None, us_cycles=0, enc=None):
        """
        Un ciclo de 10 ms.

        imu: (rumbo envuelto rad, giro rad/s) del firmware, o None sin IMU.
        us:  (frente, izq, der) en m (None = sin lectura) recientes, o None.
        adjust_yaw(delta): corrige el rumbo del IMU (deriva medida con las paredes).
        us_cycles: mediciones de ultrasónicos terminadas (APPROACH espera lecturas nuevas).
        enc: pulsos con signo de las 4 ruedas [FL, FR, RL, RR] (None = sin encoders).
        Devuelve (v, w); en APPROACH, ('duty', potencia 0..1023, sentido) durante un pulso.
        """
        c, p = self.cmd, self.p
        imu_ok = imu is not None
        if imu_ok:
            yaw, gz = imu
            if self.yaw_c is None:
                self.yaw_c = self.yaw_prev = yaw
            self.yaw_c += wrap_pi(yaw - self.yaw_prev)
            self.yaw_prev = yaw
        else:
            yaw, gz = 0.0, 0.0
        self.odom.update(enc, yaw, imu_ok, gz, dt)

        mode = c['mode']
        limit = CMD_TIMEOUT if c['from_cmd_vel'] else MOTION_CMD_TIMEOUT
        if mode != STOP and t - c['t'] > limit:
            mode = STOP
            self.timed_out = True
        elif self.count != self.last_count:
            self.timed_out = False

        if mode != self.active_mode or c['seq'] != self.active_seq:
            if mode == TURN or self.active_mode == TURN:
                self.integ = 0.0
            if mode == TURN and imu_ok:
                delta = wrap_pi(c['yaw_ref'] - yaw)
                if c['dir'] > 0.5 and delta < -0.5 * math.pi:
                    delta += 2.0 * math.pi
                if c['dir'] < -0.5 and delta > 0.5 * math.pi:
                    delta -= 2.0 * math.pi
                self.turn_target = self.yaw_c + delta
                self.turn_sign = 1.0 if delta >= 0.0 else -1.0
                self.turn_moved = t
            if mode == APPROACH:
                self.creep = {'pulse': False, 'end': 0.0, 'mark': us_cycles, 'duty': MIN_DUTY,
                              'ms': CREEP_PULSE, 'last': None, 'stuck': 0}
            self.front_hold = False
            self.boost = 0.0
            self.active_mode, self.active_seq = mode, c['seq']
            self.status = ST_RUNNING
        self.last_count = self.count

        yaw_err, lat, w_out, out = 0.0, float('nan'), 0.0, (0.0, 0.0)
        f, left, r = us if us is not None else (None, None, None)

        def blocked():
            return f is not None and f < FRONT_STOP_SAFETY

        if mode == STOP:
            self.status = ST_TIMEOUT if self.timed_out else ST_IDLE
            self.integ = 0.0
        elif mode == VEL:
            v = c['v']
            free_drive = not c.get('from_cmd_vel') and c.get('front_stop', 0.0) < 0.0
            if v > 0.0 and not free_drive and blocked():   # [4] < 0: operador, sin freno
                v = 0.0
            out, w_out = (v, c['w']), c['w']
            self.status = ST_RUNNING
        elif mode == FWD:
            if not imu_ok:
                self.status = ST_NO_IMU
            else:
                v = c['v']
                if v > 0.0 and c['front_stop'] > 0.0 and f is not None:
                    if f <= c['front_stop']:
                        self.front_hold = True
                    elif f > c['front_stop'] + 0.02:
                        self.front_hold = False
                    if not self.front_hold:
                        v = min(v, max(p['front_v_min'], p['front_k'] * (f - c['front_stop'])))
                if self.front_hold or (v > 0.0 and blocked()):
                    v = 0.0
                self.status = ST_FRONT if self.front_hold else ST_RUNNING
                corr = 0.0
                if c['flags'] & FLAG_LATERAL and v > 0.0 and us is not None:
                    e, both = self._lateral(left, r)
                    if e is not None:
                        lat = e
                        if abs(e) < p['dead_zone']:
                            e = 0.0
                        mc = math.radians(p['max_correction_deg'])
                        corr = clamp(p['k_lateral'] * e, -mc, mc)
                        if c['flags'] & FLAG_ALIGN and abs(e) < p['align_max_error']:
                            rate = p['align_rate'] if both else 0.5 * p['align_rate']
                            if adjust_yaw is not None:
                                adjust_yaw(-rate * corr * dt)
                yaw_err = wrap_pi(c['yaw_ref'] + corr - yaw)
                if abs(v) < 1e-3:
                    self.boost = 0.0
                if abs(v) >= 1e-3:
                    sgn = 1.0 if v > 0.0 else -1.0
                    if sgn != self.fwd_sign:
                        self.integ = 0.0
                        self.boost = 0.0
                    self.fwd_sign = sgn
                    if self.odom.mask:
                        meas = self.odom.v * sgn
                        if meas < BOOST_LOW * abs(v):
                            self.boost = min(self.boost + BOOST_RATE * dt, BOOST_MAX)
                        elif meas > BOOST_HIGH * abs(v):
                            self.boost = max(self.boost - BOOST_RATE * dt, 0.0)
                        v += sgn * self.boost
                    w_des = clamp(p['k_heading'] * yaw_err, -p['w_max'], p['w_max'])
                    u_max = p['fwd_diff_max'] * abs(v)
                    w_out = self._rate_pi(p['fwd_ff'], w_des, gz, 2.0 * u_max / self.wb, dt)
                    room = self.v_max - abs(w_out * self.wb / 2.0)   # la corrección primero
                    if abs(v) > room:
                        v = math.copysign(max(room, 0.3 * self.v_max), v)
                    out = (v, w_out)
        elif mode == APPROACH:
            out = self._creep(t, c, f, us_cycles)
        elif mode == TURN:
            if not imu_ok:
                self.status = ST_NO_IMU
            else:
                yaw_err = self.turn_target - self.yaw_c
                if self.status != ST_DONE:
                    pred = yaw_err - gz * p['turn_stop_lead']
                    if (abs(yaw_err) <= math.radians(p['turn_tol_deg'])
                            or pred * self.turn_sign <= 0.0):
                        self.status = ST_DONE
                        self.integ = 0.0
                    else:
                        mag = clamp(abs(p['turn_kp'] * yaw_err), p['turn_w_min'], p['turn_w_max'])
                        w_out = self._rate_pi(p['turn_ff'], math.copysign(mag, yaw_err), gz,
                                              self.w_turn_lim, dt)
                        out = (0.0, w_out)
                        if abs(gz) >= STALL_RATE:
                            self.turn_moved = t
                        stalled = t - self.turn_moved > STALL_TIME
                        self.status = ST_STALLED if stalled else ST_RUNNING

        self.state = [c['seq'], float(self.active_mode), float(self.status), yaw_err, lat, gz,
                      w_out, float(self.params_rx)] + self.odom.fields()
        return out

    def _creep(self, t, c, f, cycles):
        """Acercamiento a pulsos con el frontal (= case MOTION_APPROACH de motion.c)."""
        cr = self.creep
        target, lo, hi = c['v'], c['yaw_ref'], c['front_stop']
        if cr['pulse']:
            if t < cr['end']:
                return ('duty', cr['duty'], cr['dir'])
            cr['pulse'], cr['mark'] = False, cycles
            return (0.0, 0.0)
        if self.status == ST_DONE or cycles - cr['mark'] < CREEP_WAIT_CYCLES or f is None:
            return (0.0, 0.0)
        if lo <= f <= hi:
            self.status = ST_DONE
            return (0.0, 0.0)
        if cr['last'] is not None:
            if abs(f - cr['last']) < 0.002:
                cr['duty'] = min(MAX_DUTY, cr['duty'] + CREEP_STEP_DUTY)
                cr['ms'] = min(CREEP_MAX, cr['ms'] * 1.3)
                cr['stuck'] += 1
            else:
                cr['stuck'] = 0
                if (f - target) * (cr['last'] - target) < 0.0:
                    cr['ms'] = max(CREEP_MIN, cr['ms'] * 0.6)
        self.status = ST_STALLED if cr['stuck'] >= CREEP_STUCK else ST_RUNNING
        cr['last'] = f
        k = clamp(abs(f - target) / 0.01, 1.0, 4.0)
        cr['dir'] = 1 if f > target else -1
        cr['pulse'], cr['end'] = True, t + cr['ms'] * k
        return ('duty', cr['duty'], cr['dir'])
