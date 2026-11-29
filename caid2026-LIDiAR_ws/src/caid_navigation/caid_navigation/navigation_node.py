class EncoderStrip:
    """
    Encoders: por rueda ticks, distancia, velocidad y RPM; comparación izquierda/derecha;
    aviso de rueda trabada; e historial de 10 s de la velocidad de cada rueda.
    La velocidad sale de los ticks (más rápida que /wheel_rpm, que el firmware
    calcula una vez por segundo). Los encoders son de un canal: no ven el sentido.
    Las ruedas sin encoder (ENC_PRESENT) se muestran como 'sin encoder'.
    """

    H = 96            # alto del gráfico
    SPAN = 10.0       # segundos de historial

    def __init__(self, parent, on_reset):
        self.frame = tk.Frame(parent, bg=PANEL)
        head = tk.Frame(self.frame, bg=PANEL)
        head.grid(row=0, column=0, columnspan=6, sticky='ew', pady=(0, 4))
        tk.Label(head, text='ENCODERS · desde el último reset (velocidad con los ticks '
                            'del último segundo)',
                 bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold')).pack(side='left')
        flat_button(head, 'RESET TICKS', on_reset).pack(side='right')

        for c, h in enumerate(('RUEDA', 'TICKS', 'DIST', 'VEL', 'RPM')):
            tk.Label(self.frame, text=h, bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold'),
                     anchor='e' if c else 'w', width=7 if c else 6).grid(row=1, column=c,
                                                                         sticky='ew')
        self.rows = []
        for i, name in enumerate(WHEELS):
            r = i + 2
            name_lbl = tk.Label(self.frame, text=f'■ {name}', bg=PANEL, fg=WHEEL_COLORS[name],
                                font=(SANS, 9, 'bold italic'), anchor='w', width=6)
            name_lbl.grid(row=r, column=0, sticky='w')
            cells = []
            for c in range(1, 5):
                lbl = tk.Label(self.frame, text='—', bg=PANEL, fg=FG, font=(MONO, 10),
                               anchor='e', width=7)
                lbl.grid(row=r, column=c, sticky='ew')
                cells.append(lbl)
            self.rows.append((name_lbl, cells))

        self.summary = tk.Label(self.frame, text='', bg=PANEL, fg=MUTED, font=(MONO, 9),
                                anchor='w', justify='left')
        self.summary.grid(row=6, column=0, columnspan=5, sticky='w', pady=(4, 0))

        self.plot = tk.Canvas(self.frame, height=self.H, bg=BG, highlightthickness=0)
        self.plot.grid(row=1, column=5, rowspan=6, sticky='nsew', padx=(10, 0))
        self.frame.columnconfigure(5, weight=1)

    @staticmethod
    def _speed(pts):
        """Velocidad de cada rueda entre pts[0] y pts[-1] [m/s] (None si no hay datos)."""
        (t0, k0), (t1, k1) = pts[0], pts[-1]
        dt = t1 - t0
        if dt <= 0.05:
            return None
        return [(k1[i] - k0[i]) * M_PER_TICK / dt for i in range(4)]

    def update(self, hist, rpm, offset):
        now = time.time()
        fresh = bool(hist) and now - hist[-1][0] <= ENC_STALE_S
        rate = sum(1 for p in hist if now - p[0] <= 2.0) / 2.0
        present = [i for i in range(4) if ENC_PRESENT[i]]

        # ---- velocidad actual: ticks del último segundo
        win = [p for p in hist if now - p[0] <= ENC_SPEED_WIN + 0.1]
        speeds = self._speed(win) if fresh and len(win) >= 2 else None

        # rueda trabada: mucho más lenta que las otras ruedas CON encoder, con el robot andando
        stuck = [False] * 4
        if speeds:
            for i in present:
                others = [speeds[j] for j in present if j != i]
                if others:
                    mean = sum(others) / len(others)
                    stuck[i] = mean > 0.05 and speeds[i] < ENC_STUCK_FRAC * mean

        last = hist[-1][1] if hist else None
        for i, (name_lbl, cells) in enumerate(self.rows):
            name = WHEELS[i]
            if not ENC_PRESENT[i]:
                name_lbl.config(fg=MUTED, text=f'□ {name}')
                cells[0].config(text='sin', fg=MUTED)
                cells[1].config(text='encoder', fg=MUTED)
                cells[2].config(text='', fg=MUTED)
                cells[3].config(text='', fg=MUTED)
                continue
            name_lbl.config(fg=RED if stuck[i] else WHEEL_COLORS[name],
                            text=f'■ {name}' + ('!' if stuck[i] else ''))
            if last is None or not fresh:
                for c in cells:
                    c.config(text='—', fg=MUTED)
                continue
            ticks = last[i] - offset[i]
            cells[0].config(text=f'{ticks:d}', fg=FG)
            cells[1].config(text=f'{ticks * M_PER_TICK:5.2f} m', fg=FG)
            v = speeds[i] if speeds else 0.0
            cells[2].config(text=f'{v:4.2f}', fg=RED if stuck[i] else FG)
            r = rpm[i] if rpm and i < len(rpm) else 0.0
            cells[3].config(text=f'{r:5.0f}', fg=FG)

        # ---- resumen izquierda / derecha (solo con las ruedas que tienen encoder)
        left_idx = [i for i in (0, 2) if ENC_PRESENT[i]]
        right_idx = [i for i in (1, 3) if ENC_PRESENT[i]]
        if not fresh:
            self.summary.config(text=f'SIN DATOS ({rate:.1f} Hz): ¿llegan /wheel_ticks?', fg=RED)
        elif speeds and left_idx and right_idx:
            left = sum(speeds[i] for i in left_idx) / len(left_idx)
            right = sum(speeds[i] for i in right_idx) / len(right_idx)
            top = max(left, right)
            txt = f'IZQ {left:4.2f} m/s · DER {right:4.2f} m/s'
            color = FG
            if top > 0.03:
                diff = (left - right) / top * 100.0
                txt += f' · diferencia {diff:+5.1f} %'
                if abs(diff) > ENC_UNEVEN_PCT:
                    side = 'izquierdo' if diff < 0 else 'derecho'
                    txt += f'  <- el lado {side} tira menos'
                    color = YELLOW
            if any(stuck):
                names = ', '.join(WHEELS[i] for i in present if stuck[i])
                txt += f'\nRUEDA TRABADA O SIN SEÑAL: {names}'
                color = RED
            self.summary.config(text=txt + f'   ({rate:.1f} Hz)', fg=color)
        else:
            self.summary.config(text=f'quieto ({rate:.1f} Hz)', fg=MUTED)

        self._draw_plot(hist, now)

    def _draw_plot(self, hist, now):
        c = self.plot
        c.delete('all')
        w = max(c.winfo_width(), 80)
        h = max(c.winfo_height(), self.H)
        vmax = max(V_MAX, 0.1)

        def y_of(v):
            return h - 4 - clamp(v / vmax, 0.0, 1.0) * (h - 12)

        for frac in (0.5, 1.0):
            c.create_line(0, y_of(vmax * frac), w, y_of(vmax * frac), fill=TROUGH, dash=(2, 3))
        c.create_text(4, y_of(vmax) + 7, text=f'{vmax:.2f} m/s', anchor='w', fill=MUTED,
                      font=(MONO, 7))

        # velocidad de cada rueda con encoder a lo largo del tiempo (ventana móvil de 0.5 s)
        pts = [p for p in hist if now - p[0] <= self.SPAN + 0.6]
        series = [[] for _ in range(4)]
        k = 0
        for j in range(len(pts)):
            t, kj = pts[j]
            while k < j and t - pts[k][0] > 0.5:
                k += 1
            if k < j and now - t <= self.SPAN:
                t0, k0 = pts[k]
                dt = t - t0
                if dt > 0.05:
                    x = w * (1.0 - (now - t) / self.SPAN)
                    for i in range(4):
                        if ENC_PRESENT[i]:
                            series[i].append((x, y_of((kj[i] - k0[i]) * M_PER_TICK / dt)))
        for i, name in enumerate(WHEELS):
            if ENC_PRESENT[i] and len(series[i]) >= 2:
                flat = [v for p in series[i] for v in p]
                c.create_line(*flat, fill=WHEEL_COLORS[name], width=2)