"""
Grabación del CUADRO DE CÁMARA LIMPIO (diagnóstico, opt-in REC_CAM_CLEAN, no cambia el carro).

El .avi del HUD guarda el cuadro con el HUD y las cajas dibujadas, y solo 1 de cada
record_every_n. Para re-probar la sorpresa cuadro por cuadro hace falta el cuadro
de cámara tal cual lo recibe detect_on (ya corregido de color, sin dibujo).

Se guarda en `orillasNNN_cam.bin`, en registros:

    [u32 len][u32 idx][f64 t][len bytes JPEG]

idx = índice del cuadro PROCESADO por la visión (1, 2, ...), t = time.time() en ese
cuadro. Solo se escriben los cuadros con un rojo o verde detectado en vista y los
MARGIN cuadros anteriores y posteriores a ellos. El encode JPEG (q85) corre en un hilo
aparte como BevRecorder; si la cola se llena se descarta el cuadro (`dropped`).

Los cuadros de la ventana anterior se guardan referenciados (sin copia): el runtime
crea un array nuevo en cada captura y en cada corrección de color.
"""

import struct
import threading
import time
from collections import deque
from queue import Empty, Full, Queue

import cv2
import numpy as np

_HDR = struct.Struct("<IId")


class CamRecorder:
    def __init__(self, path: str, quality: int = 85, margin: int = 3, max_queue: int = 16):
        self.path = path
        self._f = open(path, "wb")
        self._q: Queue = Queue(maxsize=max_queue)
        self._params = [cv2.IMWRITE_JPEG_QUALITY, int(quality)]
        self._margin = max(0, int(margin))
        self._ring: deque = deque(maxlen=self._margin)   # cuadros sin color, por si entra uno
        self._hold = 0                                    # cuadros posteriores pendientes
        self.written = 0
        self.dropped = 0
        self._stopped = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def step(self, idx: int, frame: np.ndarray, has_color: bool, t: float | None = None) -> None:
        """Decide para este cuadro procesado si se graba (con margen de ±MARGIN)."""
        if self._stopped or frame is None:
            return
        t = time.time() if t is None else t
        if has_color:
            while self._ring:                       # antes: los MARGIN cuadros previos
                self._put(*self._ring.popleft())
            self._put(idx, t, frame)
            self._hold = self._margin
        elif self._hold > 0:                        # después: los MARGIN cuadros siguientes
            self._hold -= 1
            self._put(idx, t, frame)
        elif self._margin > 0:
            self._ring.append((idx, t, frame))

    def _put(self, idx, t, frame) -> None:
        try:
            self._q.put_nowait((idx, t, frame))
        except Full:
            self.dropped += 1

    def _run(self) -> None:
        while not self._stopped or not self._q.empty():
            try:
                idx, t, frame = self._q.get(timeout=0.05)
            except Empty:
                continue
            try:
                ok, buf = cv2.imencode(".jpg", frame, self._params)
                if ok:
                    data = buf.tobytes()
                    self._f.write(_HDR.pack(len(data), int(idx), float(t)))
                    self._f.write(data)
                    self.written += 1
            except Exception:
                self.dropped += 1
            finally:
                self._q.task_done()

    def stop(self) -> None:
        self._stopped = True
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)
        try:
            self._f.close()
        except Exception:
            pass
        print(f"[REC] cámara limpia: {self.written} cuadros en {self.path} "
              f"(descartados {self.dropped})", flush=True)


def read_cam_bin(path: str):
    """Itera (idx, t, frame_bgr) de un orillasNNN_cam.bin. Registros truncados se ignoran."""
    with open(path, "rb") as f:
        while True:
            hdr = f.read(_HDR.size)
            if len(hdr) < _HDR.size:
                return
            n, idx, t = _HDR.unpack(hdr)
            data = f.read(n)
            if len(data) < n:
                return
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                yield idx, t, frame
