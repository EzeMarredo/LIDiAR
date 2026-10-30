"""
Lector de stream MJPEG (multipart/x-mixed-replace) con latencia mínima.

Por qué no cv2.VideoCapture(url): el backend de FFmpeg mantiene un buffer
interno de cuadros. Si la PC procesa más lento de lo que llega el video, la
imagen que se procesa queda cada vez más vieja (cientos de ms). Acá un hilo
lee el stream sin parar y se queda SOLO con el último JPEG completo; el que
consume siempre recibe el cuadro más nuevo y los viejos se descartan.

Un JPEG empieza con el marcador SOI (FF D8) y termina con EOI (FF D9). La
OV2640 no embebe miniaturas, así que el primer EOI después de un SOI cierra
el cuadro. No hace falta interpretar los encabezados multipart.

Sin ROS: se testea con un servidor HTTP local.
"""

import threading
import time
from typing import Optional, Tuple
import urllib.request

SOI = b'\xff\xd8'
EOI = b'\xff\xd9'


class MjpegReader:

    def __init__(self, url: str, timeout: float = 3.0, chunk: int = 4096,
                 max_buffer: int = 2_000_000, logger=None, on_connect=None):
        self.url = url
        self.timeout = timeout
        self.chunk = chunk
        self.max_buffer = max_buffer
        self.log = logger
        # se llama en cada (re)conexión, antes de leer cuadros: sirve para volver
        # a aplicar los ajustes del sensor si la cámara se reinició
        self.on_connect = on_connect
        self._lock = threading.Lock()
        self._new = threading.Condition(self._lock)
        self._frame: Optional[bytes] = None
        self._stamp = 0.0
        self._seq = 0
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.frames = 0          # total recibido (para medir fps)
        self.connected = False

    # ------------------------------------------------------------ ciclo de vida
    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        with self._new:
            self._new.notify_all()
        if self._thread:
            self._thread.join(timeout=self.timeout + 1.0)

    # ------------------------------------------------------------ consumo
    def wait_frame(self, last_seq: int,
                   timeout: float = 1.0) -> Tuple[Optional[bytes], float, int]:
        """
        Bloquea hasta que haya un cuadro más nuevo que last_seq.

        Devuelve (jpeg, instante de llegada en time.time(), seq). Si vence el
        timeout devuelve (None, 0, last_seq).
        """
        with self._new:
            if self._seq == last_seq:
                self._new.wait(timeout)
            if self._seq == last_seq or self._frame is None:
                return None, 0.0, last_seq
            return self._frame, self._stamp, self._seq

    # ------------------------------------------------------------ hilo lector
    def _run(self):
        backoff = 0.5
        while self._running:
            try:
                with urllib.request.urlopen(self.url, timeout=self.timeout) as resp:
                    self.connected = True
                    backoff = 0.5
                    if self.log:
                        self.log.info(f'conectado a {self.url}')
                    if self.on_connect:
                        try:
                            self.on_connect()
                        except Exception as e:  # noqa: B902
                            if self.log:
                                self.log.warn(f'on_connect falló: {e}')
                    self._read_stream(resp)
            except Exception as e:  # noqa: B902  red caída, timeout, cámara reiniciada
                if self.log:
                    self.log.warn(f'stream {self.url}: {e}; reintento en {backoff:.1f} s')
            self.connected = False
            if self._running:
                time.sleep(backoff)
                backoff = min(backoff * 2.0, 5.0)

    def _read_stream(self, resp):
        buf = bytearray()
        while self._running:
            data = resp.read1(self.chunk) if hasattr(resp, 'read1') else resp.read(self.chunk)
            if not data:
                raise ConnectionError('el servidor cerró el stream')
            buf += data
            # puede haber más de un cuadro completo en el buffer: quedarse con el último
            last = None
            while True:
                a = buf.find(SOI)
                if a < 0:
                    buf.clear()
                    break
                b = buf.find(EOI, a + 2)
                if b < 0:
                    if a > 0:
                        del buf[:a]          # descartar basura antes del SOI
                    break
                last = bytes(buf[a:b + 2])
                del buf[:b + 2]
            if last is not None:
                with self._new:
                    self._frame = last
                    self._stamp = time.time()
                    self._seq += 1
                    self.frames += 1
                    self._new.notify_all()
            if len(buf) > self.max_buffer:   # stream corrupto: empezar de cero
                buf.clear()
