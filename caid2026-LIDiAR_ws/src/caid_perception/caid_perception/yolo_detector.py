"""
Detector YOLO (YOLO11s-pose del equipo) + geometría clásica: detección HÍBRIDA.

El modelo (best.pt / best.onnx) tiene 6 clases y 2 puntos clave por objeto:
    0 azul  1 roja  2 verde              -> flechas
    3 cubo_azul  4 cubo_rojo  5 cubo_verde -> cubos

Reparto de tareas:
    YOLO        DÓNDE está cada objeto y QUÉ es (recuadro + clase = tipo y color).
                Es robusto a la luz y al balance de blancos, y no confunde cosas
                del fondo del mismo color.
    Geometría   lo que YOLO no da con precisión, calculado DENTRO del recuadro:
                - flechas: el sentido, con analyze_arrow_contour (la misma
                  geometría de arrows.py). Si la máscara de color no alcanza,
                  se usan los 2 puntos clave del modelo (cola -> punta).
                - cubos: la distancia, con la altura aparente (mediana de las
                  columnas de la máscara, como cubes.py) y el filtro de plataforma.

La salida son los MISMOS ArrowCandidate / CubeCandidate que usan los detectores
HSV, así el tracker, la proyección y la publicación de perception_node no cambian.

Backends:
    *.onnx  onnxruntime-gpu (recomendado, "onnxruntime-gpu[cuda,cudnn]"; sin GPU usa la CPU)
    *.pt    ultralytics  (necesita PyTorch)

Sin ROS: se testea suelto (ver main() al final).
"""

from dataclasses import dataclass, fields, MISSING, replace
import math
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

# clase del modelo -> (tipo, color con el nombre que usa caid_perception)
CLASS_MAP = {
    'azul': ('arrow', 'blue'), 'roja': ('arrow', 'red'), 'verde': ('arrow', 'green'),
    'cubo_azul': ('cube', 'blue'), 'cubo_rojo': ('cube', 'red'), 'cubo_verde': ('cube', 'green'),
    # modelo del 3/12: los canastos (depósitos). Sin color: se mira adentro del recuadro
    'caja': ('basket', ''),
}
DEFAULT_NAMES = ['azul', 'roja', 'verde', 'cubo_azul', 'cubo_rojo', 'cubo_verde']


@dataclass
class YoloDet:
    kind: str                     # 'arrow' | 'cube' | 'basket'
    color: str                    # 'red' | 'green' | 'blue'
    conf: float
    x1: float
    y1: float
    x2: float
    y2: float
    kpts: np.ndarray              # (K, 3): x, y, visibilidad (0-1)

    @property
    def box(self) -> Tuple[int, int, int, int]:
        """(u, v, w, h) enteros, como los candidatos HSV."""
        u, v = int(round(self.x1)), int(round(self.y1))
        return u, v, max(1, int(round(self.x2)) - u), max(1, int(round(self.y2)) - v)


def resolve_model_path(path: str) -> str:
    """'package://caid_perception/models/best.onnx' -> ruta real en install/."""
    import os
    prefix = 'package://'
    if path.startswith(prefix):
        from ament_index_python.packages import get_package_share_directory
        pkg, _, rel = path[len(prefix):].partition('/')
        return os.path.join(get_package_share_directory(pkg), rel)
    return os.path.expanduser(path)


# ============================================================ inferencia
def _letterbox(img: np.ndarray, size: int):
    """Escala manteniendo proporción y rellena a size x size (como Ultralytics)."""
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    dx, dy = (size - nw) / 2.0, (size - nh) / 2.0
    out = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = int(round(dy - 0.1)), int(round(dx - 0.1))
    out = cv2.copyMakeBorder(out, top, size - nh - top, left, size - nw - left,
                             cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return out, r, left, top


class YoloDetector:
    """Carga el modelo y devuelve YoloDet en coordenadas de la imagen original."""

    def __init__(self, model_path: str, conf: float = 0.35, iou: float = 0.5,
                 imgsz: int = 0, names: Optional[Sequence[str]] = None, threads: int = 0,
                 class_conf: Optional[dict] = None):
        self.conf, self.iou = float(conf), float(iou)
        # confianza mínima propia de algunas clases (nombre del modelo -> conf). El
        # canasto en el piso, visto desde el robot, sale con poca confianza (4/12)
        self.class_conf = {k: float(v) for k, v in (class_conf or {}).items()}
        self.names = list(names) if names else list(DEFAULT_NAMES)
        self.backend = 'onnx' if model_path.endswith('.onnx') else 'ultralytics'
        if self.backend == 'onnx':
            import onnxruntime as ort
            if hasattr(ort, 'preload_dlls'):      # onnxruntime-gpu: carga CUDA/cuDNN de pip
                try:
                    ort.preload_dlls()
                except Exception:  # noqa: B902
                    pass
            so = ort.SessionOptions()
            if threads > 0:
                so.intra_op_num_threads = threads
            # GPU (CUDA) si está; si no, CPU. TensorRT no: aparece en la lista
            # de onnxruntime-gpu pero no está instalado y falla al cargar.
            avail = ort.get_available_providers()
            providers = [p for p in ('CUDAExecutionProvider', 'CPUExecutionProvider')
                         if p in avail]
            self.sess = ort.InferenceSession(model_path, so, providers=providers)
            self.where = self.sess.get_providers()[0]   # CUDAExecutionProvider = GPU
            inp = self.sess.get_inputs()[0]
            self.input_name = inp.name
            shp = inp.shape                       # [1, 3, H, W] (fijo en el export)
            self.imgsz = int(shp[2]) if isinstance(shp[2], int) else (imgsz or 640)
            # primera inferencia en vacío: con CUDA la primera tarda segundos (carga de
            # kernels) y, si es la del primer cuadro, las imágenes siguientes llegan viejas
            try:
                self.sess.run(None, {self.input_name: np.zeros(
                    (1, 3, self.imgsz, self.imgsz), np.float32)})
            except Exception:  # noqa: B902
                pass
            meta = self.sess.get_modelmeta().custom_metadata_map
            if 'names' in meta:                   # Ultralytics guarda las clases en el ONNX
                try:
                    d = eval(meta['names'], {'__builtins__': {}})   # dict literal {0: 'azul', ...}
                    self.names = [d[i] for i in sorted(d)]
                except Exception:  # noqa: B902
                    pass
        else:
            from ultralytics import YOLO
            import torch
            if threads > 0:
                torch.set_num_threads(threads)
            self.model = YOLO(model_path)
            # tamaño con el que se entrenó (guardado en el .pt); si no, 640
            self.imgsz = imgsz or int(self.model.overrides.get('imgsz', 640) or 640)
            self.device = 0 if torch.cuda.is_available() else 'cpu'
            self.half = self.device == 0          # FP16 en la GPU: el doble de rápido
            self.where = 'cuda' if self.half else 'cpu'
            # primera inferencia en vacío: la de verdad no tarda segundos
            self.model.predict(np.zeros((self.imgsz, self.imgsz, 3), np.uint8),
                               imgsz=self.imgsz, device=self.device, half=self.half,
                               verbose=False)
            self.names = [self.model.names[i] for i in sorted(self.model.names)]
        unknown = [n for n in self.names if n not in CLASS_MAP]
        if unknown:
            raise ValueError(f'clases del modelo sin traducción: {unknown}')
        self._thr = np.array([self.class_conf.get(n, self.conf) for n in self.names],
                             np.float32)
        self._min_conf = float(self._thr.min()) if len(self._thr) else self.conf

    # ---------------------------------------------------------------- público
    def detect(self, bgr: np.ndarray) -> List[YoloDet]:
        if self.backend == 'onnx':
            return self._detect_onnx(bgr)
        return self._detect_ultralytics(bgr)

    # ---------------------------------------------------------------- onnx
    def _detect_onnx(self, bgr):
        img, r, left, top = _letterbox(bgr, self.imgsz)
        x = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None]
        x = x.astype(np.float32) / 255.0
        out = self.sess.run(None, {self.input_name: x})[0][0]    # (4 + nc + 3K, N)
        nc = len(self.names)
        pred = out.T
        scores = pred[:, 4:4 + nc]
        cls = scores.argmax(1)
        conf = scores[np.arange(len(cls)), cls]
        keep = conf >= self._thr[cls]
        if not keep.any():
            return []
        pred, cls, conf = pred[keep], cls[keep], conf[keep]
        cx, cy, w, h = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        boxes = np.stack([cx - w / 2, cy - h / 2, w, h], 1)
        # NMS por clase (como Ultralytics): desplazar cajas según la clase
        off = cls[:, None].astype(np.float32) * 4096.0
        idx = cv2.dnn.NMSBoxes((boxes + np.c_[off, off, 0 * off, 0 * off]).tolist(),
                               conf.tolist(), self._min_conf, self.iou)
        idx = np.array(idx).reshape(-1)
        kp = pred[:, 4 + nc:].reshape(len(pred), -1, 3)
        H, W = bgr.shape[:2]
        dets = []
        for i in idx:
            x1 = (boxes[i, 0] - left) / r
            y1 = (boxes[i, 1] - top) / r
            x2 = x1 + boxes[i, 2] / r
            y2 = y1 + boxes[i, 3] / r
            k = kp[i].copy()
            k[:, 0] = (k[:, 0] - left) / r
            k[:, 1] = (k[:, 1] - top) / r
            dets.append(self._make(int(cls[i]), float(conf[i]),
                                   np.clip(x1, 0, W), np.clip(y1, 0, H),
                                   np.clip(x2, 0, W), np.clip(y2, 0, H), k))
        return dets

    # ---------------------------------------------------------------- ultralytics
    def _detect_ultralytics(self, bgr):
        res = self.model.predict(bgr, imgsz=self.imgsz, conf=self._min_conf, iou=self.iou,
                                 device=self.device, half=self.half, verbose=False)[0]
        if res.boxes is None or len(res.boxes) == 0:
            return []
        b = res.boxes.xyxy.cpu().numpy()
        c = res.boxes.cls.cpu().numpy().astype(int)
        s = res.boxes.conf.cpu().numpy()
        if res.keypoints is not None:
            k = res.keypoints.data.cpu().numpy()
        else:
            k = np.zeros((len(b), 0, 3))
        return [self._make(int(c[i]), float(s[i]), *b[i], k[i]) for i in range(len(b))
                if s[i] >= self._thr[c[i]]]

    def _make(self, cls_id, conf, x1, y1, x2, y2, kpts):
        kind, color = CLASS_MAP[self.names[cls_id]]
        return YoloDet(kind, color, conf, float(x1), float(y1), float(x2), float(y2),
                       np.asarray(kpts, np.float64))


# ============================================================ híbrido con la geometría
def _build(cls, **kw):
    """
    Crea un dataclass de caid_perception con los campos que se conocen.

    Así este módulo sigue andando aunque arrows.py / cubes.py agreguen campos:
    los que no se pasan toman su valor por defecto (o 0 si no tienen).
    """
    args = {}
    for f in fields(cls):
        if f.name in kw:
            args[f.name] = kw[f.name]
        elif f.default is MISSING and f.default_factory is MISSING:
            args[f.name] = 0.0
    return cls(**args)


def _roi(det: YoloDet, shape, pad_frac: float):
    H, W = shape[:2]
    u, v, w, h = det.box
    p = int(round(pad_frac * max(w, h)))
    x0, y0 = max(0, u - p), max(0, v - p)
    x1, y1 = min(W, u + w + p), min(H, v + h + p)
    return x0, y0, x1, y1


def _color_mask(hsv, colors, name, x0, y0, x1, y1, open_px, close_px):
    from caid_perception.colors import clean_mask
    cc = next((c for c in colors if c.name == name), None)
    if cc is None:
        return None
    return clean_mask(cc.mask(hsv[y0:y1, x0:x1]), open_px, close_px)


@dataclass
class HybridParams:
    roi_pad: float = 0.15          # margen alrededor del recuadro de YOLO (fracción)
    min_mask_frac: float = 0.15    # máscara de color / área del recuadro para usarla
    # altura de la máscara del cubo / alto del recuadro: menos que esto (cara en sombra)
    # y la distancia sale del recuadro de YOLO
    cube_mask_min_frac: float = 0.75
    kpt_min_vis: float = 0.5       # visibilidad mínima de los puntos clave
    kpt_tip_index: int = 0         # punto clave de la PUNTA (0 verificado; -1 = automático)
    kpt_conf_factor: float = 0.8   # la flecha resuelta solo por puntos clave vale un poco menos


class KptTipVote:
    """Aprende qué punto clave es la punta comparando con la geometría (modo automático)."""

    def __init__(self):
        self.votes = [0, 0]

    def add(self, geo_angle: float, kpts: np.ndarray):
        for tip in (0, 1):
            a = _kpt_angle(kpts, tip)
            if a is None:
                continue
            if abs(math.remainder(a - geo_angle, 2 * math.pi)) < math.radians(45):
                self.votes[tip] += 1

    def tip(self, fixed: int) -> Optional[int]:
        if fixed in (0, 1):
            return fixed
        a, b = self.votes
        if a + b < 10:
            return None                    # todavía no hay evidencia
        return 0 if a > b else 1


def _kpt_angle(kpts: np.ndarray, tip: int) -> Optional[float]:
    if kpts.shape[0] < 2:
        return None
    t, c = kpts[tip], kpts[1 - tip]
    dx, dy = t[0] - c[0], t[1] - c[1]
    if math.hypot(dx, dy) < 3.0:
        return None
    return math.atan2(-dy, dx)            # v de la imagen crece hacia abajo


def yolo_arrows(dets: List[YoloDet], hsv: np.ndarray, colors, arrow_p,
                hp: HybridParams, vote: KptTipVote):
    """Flechas: recuadro y color de YOLO, sentido por geometría (o por puntos clave)."""
    from caid_perception.arrows import (analyze_arrow_contour, ArrowCandidate, ArrowShape,
                                        direction_from_angle, UNKNOWN)
    from caid_perception.colors import COLOR_IDS
    out = []
    for d in dets:
        if d.kind != 'arrow':
            continue
        u, v, w, h = d.box
        x0, y0, x1, y1 = _roi(d, hsv.shape, hp.roi_pad)
        shape, solidity = None, 0.0
        mask = _color_mask(hsv, colors, d.color, x0, y0, x1, y1,
                           arrow_p.open_px, arrow_p.close_px)
        if mask is not None and np.count_nonzero(mask) >= hp.min_mask_frac * w * h:
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            if cnts:
                cnt = max(cnts, key=cv2.contourArea) + np.array([x0, y0])
                shape = analyze_arrow_contour(cnt, arrow_p)
                if shape is not None:
                    hull = cv2.contourArea(cv2.convexHull(cnt))
                    solidity = cv2.contourArea(cnt) / hull if hull > 0 else 0.0
                    vote.add(shape.angle, d.kpts)
        conf = d.conf
        direction = None
        if shape is None:
            # sin geometría (lejos, luz rara, flecha borrosa): sentido por los puntos clave
            tip = vote.tip(hp.kpt_tip_index)
            ang = None
            if (tip is not None and d.kpts.shape[0] >= 2
                    and d.kpts[:, 2].min() >= hp.kpt_min_vis):
                ang = _kpt_angle(d.kpts, tip)
            if ang is not None:
                t, c = d.kpts[tip, :2], d.kpts[1 - tip, :2]
                base = (float(c[0]), float(c[1]))
                apex = (float(t[0]), float(t[1]))
                conf *= hp.kpt_conf_factor
            else:
                # Ni forma ni puntos clave (flecha lejana, chica): YOLO igual dice que
                # es una flecha y de qué color. Se publica con sentido UNKNOWN: la
                # misión ya puede fijar el color y la navegación la ignora hasta que,
                # más cerca, se vea el sentido. Antes se descartaba.
                ang, direction = 0.0, UNKNOWN
                apex = base = (u + w / 2.0, v + h / 2.0)
                conf *= hp.kpt_conf_factor
            shape = _build(ArrowShape, angle=ang, tip_fraction=0.0, length_class=0,
                           class_conf=1.0, wing_ratio=0.0, apex_offset=0.0,
                           apex=apex, base_mid=base)
        if direction is None:
            direction = direction_from_angle(shape.angle)
        out.append(_build(ArrowCandidate, color=d.color, color_id=COLOR_IDS[d.color],
                          direction=direction, shape=shape,
                          u=u, v=v, w=w, h=h, solidity=float(solidity), confidence=float(conf)))
    return out


def yolo_cubes(dets: List[YoloDet], hsv: np.ndarray, colors, cube_p, projector,
               hp: HybridParams):
    """Cubos: recuadro y color de YOLO, distancia por altura aparente + filtro de plataforma."""
    from caid_perception.colors import COLOR_IDS
    from caid_perception.cubes import CubeCandidate
    out = []
    H, W = hsv.shape[:2]
    for d in dets:
        if d.kind != 'cube':
            continue
        u, v, w, h = d.box
        position = None
        cut_v = v <= cube_p.border_px or v + h >= H - cube_p.border_px
        if projector is not None and not cut_v:
            # (cortado arriba o abajo, la altura aparente no es la real: el cubo se
            # publica igual, sin posición; antes se descartaba)
            # altura aparente: mediana de las columnas de la máscara de color (no depende
            # del giro del cubo); si la máscara no sirve, el alto del recuadro de YOLO
            h_px = float(h)
            mask = _color_mask(hsv, colors, d.color, u, v, u + w, v + h,
                               cube_p.open_px, cube_p.close_px)
            if mask is not None and np.count_nonzero(mask) >= hp.min_mask_frac * w * h:
                cols = np.count_nonzero(mask, axis=0)
                h_mask = float(np.median(cols[cols > 0]))
                # Con la cara de abajo en sombra la máscara de color toma solo la parte de
                # arriba: el cubo parecía la mitad de alto y el doble de lejos (pista 2/12:
                # 1.37 m con el frontal en 0.57). Ahí vale el recuadro de YOLO.
                h_px = h_mask if h_mask >= hp.cube_mask_min_frac * h else float(h)
            v_mid = v + h / 2.0
            position = projector.from_vertical_size(u + w / 2.0, v_mid - h_px / 2.0,
                                                    v_mid + h_px / 2.0, cube_p.cube_size)
            if position is not None and cube_p.platform_height >= 0.0:
                z_exp = cube_p.platform_height + 0.5 * cube_p.cube_size
                if abs(position[2] - z_exp) > cube_p.platform_tol:
                    continue                  # no está a la altura de la plataforma
        out.append(_build(CubeCandidate, color=d.color, color_id=COLOR_IDS[d.color],
                          u=u, v=v, w=w, h=h, area=float(w * h), solidity=1.0,
                          confidence=float(d.conf), position=position))
    return out


def _color_zones(hsv, colors, box, min_zone_frac, min_col_fill):
    """Zonas de color de un recuadro, de izquierda a derecha: [(color, u, ancho)]."""
    from caid_perception.colors import clean_mask
    H, W = hsv.shape[:2]
    u, v, w, h = box
    u0, v0 = max(0, u), max(0, v)
    roi = hsv[v0:min(H, v + h), u0:min(W, u + w)]
    zones = []
    if roi.size:
        rw = roi.shape[1]
        counts = {cc.name: np.count_nonzero(clean_mask(cc.mask(roi), 3, 5), axis=0)
                  for cc in colors}
        # alto de la tira de colores (no del recuadro): visto desde el robot, con el
        # canasto en el piso, la tira es finita y el recuadro de YOLO incluye piso
        band = max((int(c.max()) for c in counts.values() if c.size), default=0)
        for cc in colors:
            cols = np.flatnonzero(counts[cc.name] >= max(3, min_col_fill * band))
            if len(cols) < max(3, min_zone_frac * rw):
                continue
            zones.append((cc, u0 + int(cols[0]), int(cols[-1] - cols[0] + 1)))
    zones.sort(key=lambda z: z[1])
    return zones


def _overlap(a, b):
    """Fracción del recuadro a (u, v, w, h) que cae dentro de b."""
    ix = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    return ix * iy / float(max(1, a[2] * a[3]))


def baskets_from_cubes(dets, hsv, colors, min_aspect=1.8, min_zone_frac=0.2, border_px=4):
    """
    Corrige los "cubos" de YOLO que en realidad son el canasto.

    Con el canasto en el piso, visto desde el robot, YOLO lo marcaba como un cubo
    grande (pista 4/12). Un cubo es de un solo color y más o menos cuadrado; el canasto
    es una tira con dos o tres colores uno al lado del otro. Un "cubo" que es mucho más
    ancho que alto (min_aspect) o que tiene dos colores de al menos min_zone_frac del
    ancho cada uno pasa a ser canasto. Un cubo adentro de un canasto que YOLO sí vio se
    descarta (es parte del canasto). Un cubo cortado arriba o abajo (muy cerca, al
    agarrarlo) parece ancho sin serlo: ahí no se mira la proporción.
    """
    H = hsv.shape[0]
    baskets = [d.box for d in dets if d.kind == 'basket']
    out = []
    for d in dets:
        if d.kind == 'cube':
            u, v, w, h = d.box
            if any(_overlap(d.box, b) > 0.5 for b in baskets):
                continue
            cut = v <= border_px or v + h >= H - border_px
            if ((w >= min_aspect * h and not cut)
                    or len(_color_zones(hsv, colors, d.box, min_zone_frac, 0.3)) >= 2):
                d = replace(d, kind='basket', color='')
        out.append(d)
    return out


def big_cubes_to_baskets(dets, projector, min_width=0.06, border_px=4, img_h=None):
    """
    Un "cubo" que en el piso mide más de min_width de ancho es una zona del canasto.

    Los cubos miden 2 cm; cada zona del canasto 11.3 x 9.4 cm y el canasto entero
    33.7 x 9.4 cm (medidos 9/12). YOLO ve cada zona como un cubo de su color: con el
    ancho real (borde de abajo proyectado al piso) se separan sin depender de ver los
    tres colores juntos. Pasa a kind 'basket' con su color. Sin proyección (sin TF) o
    con el borde de abajo cortado por la imagen no se mide y queda como estaba.
    """
    if projector is None or min_width <= 0.0:
        return dets
    out = []
    for d in dets:
        if d.kind == 'cube':
            u, v, w, h = d.box
            if img_h is None or v + h < img_h - border_px:
                wm = projector.metric_width(float(u), float(u + w), float(v + h))
                if wm is not None and wm >= min_width:
                    d = replace(d, kind='basket')
        out.append(d)
    return out


def cube_groups_to_baskets(dets, min_colors=3, min_v_overlap=0.3, max_gap=1.0):
    """
    Tres cubos juntos de colores distintos = el depósito (pista 4/12 y 9/12).

    YOLO ve las zonas del canasto como cubos sueltos (rojo, verde, azul uno al lado del
    otro). Dos cubos son vecinos si son de colores distintos, están a la misma altura (se
    pisan al menos min_v_overlap del más bajo en vertical) y los separa menos de max_gap
    veces el ancho del más angosto. Un grupo de vecinos con min_colors colores
    distintos es el canasto: cada cubo pasa a ser la zona de su color (kind 'basket' con
    su color) y deja de ser cubo.
    """
    idx = [i for i, d in enumerate(dets) if d.kind == 'cube']
    if len(idx) < min_colors:
        return dets
    parent = {i: i for i in idx}

    def root(i):
        while parent[i] != i:
            i = parent[i]
        return i

    def near(a, b):
        ua, va, wa, ha = a.box
        ub, vb, wb, hb = b.box
        if a.color == b.color:
            return False
        if min(va + ha, vb + hb) - max(va, vb) < min_v_overlap * min(ha, hb):
            return False
        gap = max(ua, ub) - min(ua + wa, ub + wb)
        return gap <= max_gap * min(wa, wb)

    for n, i in enumerate(idx):
        for j in idx[n + 1:]:
            if near(dets[i], dets[j]):
                parent[root(i)] = root(j)
    groups = {}
    for i in idx:
        groups.setdefault(root(i), []).append(i)
    as_basket = set()
    for members in groups.values():
        if len({dets[i].color for i in members}) >= min_colors:
            as_basket.update(members)
    return [replace(d, kind='basket') if i in as_basket else d for i, d in enumerate(dets)]


def yolo_deposits(dets, hsv, colors, projector=None, min_zone_frac=0.08, min_col_fill=0.3):
    """
    Canastos de YOLO ('caja') partidos en sus zonas de color (lo que va a /perception/deposit).

    El canasto es una sola tira con los tres colores uno al lado del otro (azul, verde,
    rojo): YOLO lo encuentra entero y acá se separa cada zona. Una columna del recuadro
    es de un color si tiene al menos min_col_fill del alto de la tira de colores (la
    columna más llena de cualquier color) de ese color; la zona va de la
    primera a la última columna así y tiene que ocupar min_zone_frac del ancho. Cada zona
    es un depósito con su recuadro y su posición (el piso bajo su centro). Sin ninguna
    zona clara se publica el canasto entero sin color (deposit_id 0).
    """
    from caid_perception.deposits import DEPOSIT_ID, DepositCandidate
    out = []
    for d in dets:
        if d.kind != 'basket':
            continue
        u, v, w, h = d.box
        by_name = {cc.name: cc for cc in colors}
        if d.color in by_name:
            zones = [(by_name[d.color], u, w)]     # cubo de un grupo: ya sabe su color
        else:
            zones = _color_zones(hsv, colors, d.box, min_zone_frac, min_col_fill)
        if not zones:
            zones = [(None, u, w)]
        for cc, zu, zw in zones:
            pos = None
            if projector is not None:
                pos = projector.project(zu + zw / 2.0, float(v + h), 0.0)   # piso bajo la zona
            cid = cc.color_id if cc is not None else 0
            out.append(DepositCandidate(cc.name if cc is not None else '', cid,
                                        DEPOSIT_ID.get(cid, 0) if cc is not None else 0,
                                        zu, v, zw, h, float(zw * h), float(d.conf), pos))
    out.sort(key=lambda c: -c.area)
    return out


# ============================================================ prueba suelta
def main():
    """Prueba suelta: python3 -m caid_perception.yolo_detector modelo imagen [salida]."""
    import sys
    import time
    model, img_path = sys.argv[1], sys.argv[2]
    det = YoloDetector(model)
    img = cv2.imread(img_path)
    det.detect(img)                           # la primera inferencia es más lenta
    t0 = time.time()
    n = 10
    for _ in range(n):
        dets = det.detect(img)
    print(f'{det.backend} {det.imgsz}px: {1000 * (time.time() - t0) / n:.0f} ms por imagen')
    for d in dets:
        print(f'{d.kind:5s} {d.color:5s} {d.conf:.2f} box=({d.x1:.0f},{d.y1:.0f},{d.x2:.0f},'
              f'{d.y2:.0f}) kpts={np.round(d.kpts, 1).tolist()}')
        cv2.rectangle(img, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (0, 255, 255), 2)
        for i, (x, y, s) in enumerate(d.kpts):
            if s > 0.5:
                cv2.circle(img, (int(x), int(y)), 4, (0, 0, 255) if i else (255, 0, 0), -1)
    if len(sys.argv) > 3:
        cv2.imwrite(sys.argv[3], img)


if __name__ == '__main__':
    main()
