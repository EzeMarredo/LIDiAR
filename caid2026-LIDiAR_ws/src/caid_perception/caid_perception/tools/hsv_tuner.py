"""
Ajuste de umbrales HSV con sliders, sin ROS.

Uso:
    ros2 run caid_perception hsv_tuner --source http://192.168.4.10:81/stream
    ros2 run caid_perception hsv_tuner --source foto.jpg
    ros2 run caid_perception hsv_tuner --source carpeta_con_fotos/

Teclas:
    1 / 2 / 3   editar rojo / verde / azul
    click       imprime el HSV del píxel (para saber dónde poner los rangos)
    espacio     congelar / descongelar el cuadro
    n           siguiente imagen (si la fuente es una carpeta)
    s           guardar hsv_calib.yaml (listo para pegar en caid_params.yaml)
    q / Esc     salir

Si H_lo > H_hi el rango "da la vuelta" por 0: así se describe el rojo con un
solo par de sliders, que después se guarda como dos intervalos.
"""

import argparse
import glob
import os

from caid_perception.colors import DEFAULT_COLORS, flatten
import cv2
import numpy as np

WIN = 'hsv_tuner'
COLORS = ['red', 'green', 'blue']
SLIDERS = ['H_lo', 'H_hi', 'S_lo', 'S_hi', 'V_lo', 'V_hi']


def to_slider(intervals):
    """Lista de intervalos -> 6 valores de slider (el rojo vuelve como H_lo > H_hi)."""
    if len(intervals) == 2:          # rojo: [0, a] U [b, 179]
        (lo1, hi1), (lo2, hi2) = sorted(intervals, key=lambda iv: iv[0][0])
        return [lo2[0], hi1[0], min(lo1[1], lo2[1]), max(hi1[1], hi2[1]),
                min(lo1[2], lo2[2]), max(hi1[2], hi2[2])]
    (lo, hi), = intervals
    return [lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]]


def from_slider(v):
    h_lo, h_hi, s_lo, s_hi, v_lo, v_hi = v
    if h_lo <= h_hi:
        return [((h_lo, s_lo, v_lo), (h_hi, s_hi, v_hi))]
    return [((0, s_lo, v_lo), (h_hi, s_hi, v_hi)), ((h_lo, s_lo, v_lo), (179, s_hi, v_hi))]


def mask_of(hsv, intervals):
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in intervals:
        m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    return m


class Source:

    def __init__(self, src):
        self.files, self.idx, self.cap = [], 0, None
        if os.path.isdir(src):
            self.files = sorted(sum((glob.glob(os.path.join(src, e))
                                     for e in ('*.jpg', '*.png', '*.jpeg')), []))
        elif os.path.isfile(src):
            self.files = [src]
        else:
            self.cap = cv2.VideoCapture(src)

    def read(self, advance=False):
        if self.cap is not None:
            ok, f = self.cap.read()
            return f if ok else None
        if advance:
            self.idx = (self.idx + 1) % len(self.files)
        return cv2.imread(self.files[self.idx])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', required=True, help='URL del stream, imagen o carpeta')
    ap.add_argument('--out', default='hsv_calib.yaml')
    ap.add_argument('--blur', type=int, default=3)
    args, _ = ap.parse_known_args()

    src = Source(args.source)
    state = {c: to_slider(DEFAULT_COLORS[c]) for c in COLORS}
    current = {'c': 'red'}
    frame = {'img': None, 'hsv': None, 'frozen': False}

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)

    def load_sliders():
        for name, val in zip(SLIDERS, state[current['c']]):
            cv2.setTrackbarPos(name, WIN, int(val))

    for i, name in enumerate(SLIDERS):
        cv2.createTrackbar(name, WIN, 0, 179 if name.startswith('H') else 255, lambda _v: None)
    load_sliders()

    def on_click(event, x, y, _flags, _p):
        if event == cv2.EVENT_LBUTTONDOWN and frame['hsv'] is not None:
            h, w = frame['hsv'].shape[:2]
            if x < w:      # la mitad izquierda es la imagen original
                print(f'pixel ({x},{y}) HSV = {tuple(int(v) for v in frame["hsv"][y, x])}')
    cv2.setMouseCallback(WIN, on_click)

    while True:
        if not frame['frozen'] or frame['img'] is None:
            img = src.read()
            if img is not None:
                if args.blur > 1:
                    img = cv2.GaussianBlur(img, (args.blur | 1, args.blur | 1), 0)
                frame['img'], frame['hsv'] = img, cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        if frame['img'] is None:
            cv2.waitKey(30)
            continue
        state[current['c']] = [cv2.getTrackbarPos(n, WIN) for n in SLIDERS]
        m = mask_of(frame['hsv'], from_slider(state[current['c']]))
        vis = cv2.bitwise_and(frame['img'], frame['img'], mask=m)
        both = np.hstack([frame['img'], vis])
        cv2.putText(both, f'editando: {current["c"]}  (1/2/3, s guarda, q sale)', (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imshow(WIN, both)
        k = cv2.waitKey(30) & 0xFF
        if k in (ord('q'), 27):
            break
        if k in (ord('1'), ord('2'), ord('3')):
            current['c'] = COLORS[k - ord('1')]
            load_sliders()
        elif k == ord(' '):
            frame['frozen'] = not frame['frozen']
        elif k == ord('n'):
            img = src.read(advance=True)
            if img is not None:
                frame['img'], frame['hsv'] = img, cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        elif k == ord('s'):
            with open(args.out, 'w') as f:
                f.write('# pegar dentro de perception_node: ros__parameters:\n')
                for c in COLORS:
                    f.write(f'    hsv.{c}: {flatten(from_slider(state[c]))}\n')
            print(f'guardado {args.out}')
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
