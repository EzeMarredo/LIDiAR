"""
Filtro temporal de flechas: votación k de n sobre pistas (tracks).

Por qué: un falso positivo manda al robot por mal camino y cuesta mucho más
tiempo que un falso negativo (que solo hace explorar un poco más). Así que
una flecha recién se publica como confirmada cuando aparece en al menos
k de los últimos n cuadros, con el mismo color, y se vota su sentido y su
clase de largo.

Asociación cuadro a cuadro: vecino más cercano en la imagen, mismo color y
distancia del centro menor que 'gate_px'. Alcanza porque entre dos cuadros
(50-70 ms) la flecha se mueve pocos píxeles.
"""

from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional

from caid_perception.arrows import ArrowCandidate
import numpy as np


@dataclass
class TrackerParams:
    window: int = 5          # n
    min_hits: int = 3        # k
    gate_px: float = 60.0
    max_missed: int = 5      # cuadros sin ver la flecha antes de borrar la pista


@dataclass
class ArrowTrack:
    track_id: int
    color_id: int
    hits: Deque[Optional[ArrowCandidate]] = field(default_factory=deque)
    missed: int = 0

    @property
    def last(self) -> Optional[ArrowCandidate]:
        for c in reversed(self.hits):
            if c is not None:
                return c
        return None

    def center(self):
        c = self.last
        return np.array([c.u + c.w / 2.0, c.v + c.h / 2.0])


@dataclass
class ConfirmedArrow:
    track_id: int
    candidate: ArrowCandidate        # la detección más reciente (bbox, ángulo)
    direction: int                   # voto mayoritario
    length_class: int                # voto mayoritario
    confidence: float                # fracción de votos * confianza media


class ArrowTracker:

    def __init__(self, p: TrackerParams):
        self.p = p
        self.tracks: List[ArrowTrack] = []
        self._next_id = 0

    def update(self, detections: List[ArrowCandidate]) -> List[ConfirmedArrow]:
        unmatched = list(detections)
        for tr in self.tracks:
            ref = tr.last
            best, best_d = None, self.p.gate_px
            for det in unmatched:
                if ref is None or det.color_id != tr.color_id:
                    continue
                d = float(np.linalg.norm(np.array([det.u + det.w / 2.0,
                                                   det.v + det.h / 2.0]) - tr.center()))
                if d < best_d:
                    best, best_d = det, d
            tr.hits.append(best)
            if best is not None:
                unmatched.remove(best)
                tr.missed = 0
            else:
                tr.missed += 1
            while len(tr.hits) > self.p.window:
                tr.hits.popleft()
        for det in unmatched:
            tr = ArrowTrack(self._next_id, det.color_id)
            self._next_id += 1
            tr.hits.append(det)
            self.tracks.append(tr)
        # Una pista sin ninguna detección dentro de la ventana no tiene posición
        # (last = None) y no puede asociarse: se borra aunque missed <= max_missed.
        # Con window = max_missed = 5 eso pasaba al quinto cuadro sin ver la
        # flecha, y la próxima detección del mismo color rompía center().
        self.tracks = [t for t in self.tracks
                       if t.missed <= self.p.max_missed and t.last is not None]
        return [c for c in (self._confirm(t) for t in self.tracks) if c is not None]

    def _confirm(self, tr: ArrowTrack) -> Optional[ConfirmedArrow]:
        seen = [c for c in tr.hits if c is not None]
        if len(seen) < self.p.min_hits or tr.hits[-1] is None:
            return None
        direction, n_dir = Counter(c.direction for c in seen).most_common(1)[0]
        length, n_len = Counter(c.shape.length_class for c in seen).most_common(1)[0]
        # exige mayoría también en el voto, no solo en la cantidad de cuadros
        if n_dir < self.p.min_hits or n_len < self.p.min_hits:
            return None
        agree = min(n_dir, n_len) / float(self.p.window)
        conf = agree * float(np.mean([c.confidence for c in seen]))
        return ConfirmedArrow(tr.track_id, tr.last, direction, length, conf)
