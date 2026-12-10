"""Localización en el tapete: odometría del ESP + distancias contra el mapa conocido.

EKF sobre la pose del eje trasero (x, y, rumbo), en mm y grados del tapete
(0 = +y, 90 = +x). Predicción: los incrementos de odometría del ESP (px, py,
yaw del ACK, encoder + IMU). Corrección: cada sensor de distancia del ACK
(ultrasónicos dL/dR/dF en cm, ToF tL/tR/tB/tF en mm) contra la distancia que
predice un ray-casting sobre el mapa COMPLETO (paredes, isla, señales y maderas
del cajón). Una medición solo se usa si el rayo esperado pega en pared o isla
(superficie plana conocida) con buen ángulo; si lo más cercano es una señal o
una madera, se descarta. En carrera, la guarda opt-in comprueba también el
cono del ToF para descartar ecos de obstáculos conocidos fuera del eje.
El visor de maniobras también
usa caras de las maderas con el cajón fijado.

Salida para el ESP: la transformación odometría -> tapete (tx, ty, th) con
mundo = (tx, ty) + px·F + py·L, F = (sin th, cos th), L = (-cos th, sin th),
rumbo = th - yaw. Las correcciones solo mueven esa transformación.
"""

from __future__ import annotations

from collections import deque
import functools
import math
import os
import re
import time

import numpy as np

from . import config as C
from .wro_field import INNER_HALF_MM, OUTER_HALF_MM, SEATS, SIGN_MM, _barrier_corners, section_to_world, w_axis
_ALL_SEATS = [section_to_world(_s, *SEATS[_t]) for _s in "NESW" for _t in SEATS]

# tipo de superficie
_WALL, _ISLAND, _SIGN, _BARRIER = 0, 1, 2, 3

# (nombre en el ACK, montaje en config.SENSOR_MOUNTS, escala a mm, cono, alcance máx)
_US_HALF_CONE = 15.0
_US_MAX_INC = 20.0
_US_OFFS = np.arange(-_US_HALF_CONE, _US_HALF_CONE + 0.1, 3.0)   # rayos del cono (_expect), constantes
_TOF_OFFS = np.array([0.0])
_TOF_CONE_OFFS = np.radians(np.linspace(-13.5, 13.5, 19))
_SENSORS = (
    ("dL", "us_left", 10.0, "us"),
    ("dR", "us_right", 10.0, "us"),
    ("dF", "us_front", 10.0, "us"),
    ("tL", "tof_left", 1.0, "tof"),
    ("tR", "tof_right", 1.0, "tof"),
    ("tB", "tof_rear", 1.0, "tof"),
    ("tF", "tof_front", 1.0, "tof"),
)


@functools.cache
def _ack_re(key: str):
    return re.compile(r"(?:^|,)" + key + r"=(-?[\d.]+)")


def _ack_num(ack: str, key: str):
    m = _ack_re(key).search(ack)
    return float(m.group(1)) if m else None


def _rect_segments(x0, y0, x1, y1, kind):
    return [((x0, y0), (x1, y0), kind), ((x1, y0), (x1, y1), kind),
            ((x1, y1), (x0, y1), kind), ((x0, y1), (x0, y0), kind)]


def build_segments(seats: dict, parking: str | None, park_w: float | None = None):
    segs = []
    o, i = OUTER_HALF_MM, INNER_HALF_MM
    segs += _rect_segments(-o, -o, o, o, _WALL)
    segs += _rect_segments(-i, -i, i, i, _ISLAND)
    h = SIGN_MM / 2.0
    for (sec, seat), _color in seats.items():
        if seat not in SEATS:
            continue
        sx, sy = section_to_world(sec, *SEATS[seat])
        segs += _rect_segments(sx - h, sy - h, sx + h, sy + h, _SIGN)
    if parking is not None:
        for box in (_barrier_corners(parking) if park_w is None else _barrier_corners(parking, park_w)):
            xs = [p[0] for p in box]
            ys = [p[1] for p in box]
            segs += _rect_segments(min(xs), min(ys), max(xs), max(ys), _BARRIER)
    a = np.array([s[0] for s in segs], float)
    b = np.array([s[1] for s in segs], float)
    k = np.array([s[2] for s in segs], int)
    return a, b, k


def raycast(origins: np.ndarray, dirs: np.ndarray, segs, max_mm: float = 4000.0, *, face=False):
    """Distancia, tipo y |cos| del primer impacto; face devuelve índice y fracción del segmento."""
    a, b, kind = segs
    e = b - a                                            # (S,2)
    ox, oy = origins[:, 0:1], origins[:, 1:2]            # (R,1)
    dx, dy = dirs[:, 0:1], dirs[:, 1:2]
    den = dx * e[None, :, 1] - dy * e[None, :, 0]        # (R,S)
    wx = a[None, :, 0] - ox
    wy = a[None, :, 1] - oy
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (wx * e[None, :, 1] - wy * e[None, :, 0]) / den
        u = (wx * dy - wy * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 1e-6) & (u >= 0.0) & (u <= 1.0)
    t = np.where(ok, t, np.inf)
    j = np.argmin(t, axis=1)
    d = t[np.arange(len(t)), j]
    en = e[j] / np.linalg.norm(e[j], axis=1, keepdims=True)
    cos_inc = np.abs(dirs[:, 0] * en[:, 1] - dirs[:, 1] * en[:, 0])     # |dir · normal|
    hit = np.isfinite(d) & (d <= max_mm)
    if face:
        return np.where(hit, d, np.inf), j, u[np.arange(len(t)), j], cos_inc
    return np.where(hit, d, np.inf), np.where(hit, kind[j], -1), cos_inc


class Localizer:
    def __init__(self, seats: dict, parking: str | None, x: float, y: float, heading_deg: float,
                 park_w: float | None = None):
        self.park_w = park_w
        self.park_axis = w_axis(parking) if parking is not None else None
        self.segs = build_segments(seats, parking, park_w)
        self.occlusion_segs = self.segs
        self.x = np.array([x, y, math.radians(heading_deg)], float)
        # El rumbo del BNO085 es bueno (deriva ~0.5°/min): poca incertidumbre de
        # rumbo, así una sola medición rara no lo gira varios grados.
        self.P = np.diag([30.0 ** 2, 30.0 ** 2, math.radians(0.5) ** 2])
        self.odom = None                 # (px, py, yaw) del último ACK usado
        self.last = {}
        self.n_used = 0
        self.n_rej = 0
        self.n_reanchor = 0
        self._rej = {}
        self._rej_lat = {}               # tL/tR fuera del gate: [(x, y, nu)] mientras digan lo mismo
        self._tf_n = 0                   # lecturas tF válidas vistas (para exigir candidatas seguidas)
        self.n_tf_wall = 0
        self._prev_z = {}
        self._prev_ack_yaw = None
        self._dyaw = 0.0                 # |Δyaw| (°) entre este ACK y el anterior (giro rápido)
        self._yaw_rate = 0.0             # |°/s| medido en ventanas de >= 0.1 s (LOC_TURN_RATE_DPS)
        self._odom_yaw_history = deque()
        self._rate_ref = None            # (t, yaw) del inicio de la ventana
        self.anchor_segs = None          # señales reales (DigitalMap.confirmed) como referencia del ToF lateral
        self._anchor_key = None
        self.n_sign = 0

    def set_map(self, seats: dict, unknown, parking: str | None, park_w: float | None = None) -> None:
        """Señales conocidas + asientos sin resolver (tapan el rayo igual)."""
        if park_w is not None:
            self.park_w = park_w
        allseats = dict(seats)
        for key in unknown or ():
            allseats.setdefault(key, "?")
        self.park_axis = w_axis(parking) if parking is not None else None
        self.segs = build_segments(allseats, parking, self.park_w)
        if C.LOC_RACE_TOF_OCCLUSION_MM is not None:
            self.occlusion_segs = build_segments(seats, parking, self.park_w)

    def set_anchors(self, seats: dict) -> None:
        """Señales confirmadas por el mapa (sin fantasmas de fila) que el ToF lateral puede usar de referencia."""
        key = tuple(sorted(seats))
        if key == self._anchor_key:
            return
        self._anchor_key = key
        if not seats:
            self.anchor_segs = None
            return
        a, b, k = build_segments(seats, None)
        m = k == _SIGN
        self.anchor_segs = (a[m], b[m], k[m])

    def _sign_cone(self, state, mount) -> float:
        """Distancia a la cara de señal más cercana dentro del cono del ToF (el VL53 devuelve lo más cercano)."""
        x, y, h = state
        right, fwd, angle = mount
        origin = (x + fwd * math.sin(h) + right * math.cos(h), y + fwd * math.cos(h) - right * math.sin(h))
        half = float(getattr(C, "LOC_TOF_SIGN_HALF_DEG", 7.0))   # ROI 8 del firmware: cono ~14° total (twin/params.py)
        ang = h + math.radians(angle) + np.radians(np.linspace(-half, half, 11))
        dirs = np.column_stack((np.sin(ang), np.cos(ang)))
        d, _k, _c = raycast(np.broadcast_to(origin, dirs.shape), dirs, self.anchor_segs)
        return float(np.min(d))

    def _sign_corner_active(self, ack: str) -> bool:
        """Esquina temprana o giro rápido: un ToF lateral contra bloque observa mal el rumbo."""
        tc_lim = getattr(C, "LOC_SIGN_CORNER_TC_MAX", None)
        tc = _ack_num(ack, "tc")
        corner = tc_lim is not None and tc is not None and int(tc) <= int(tc_lim)
        ystep = getattr(C, "LOC_SIGN_TURN_YAW_DEG", None)
        yaw = _ack_num(ack, "yaw")
        fast = False
        if ystep is not None and yaw is not None:
            rate = getattr(C, "LOC_TURN_RATE_DPS", None)
            fast = self._yaw_rate > float(rate) if rate is not None else self._dyaw > float(ystep)
        return corner or fast

    def _turn_reject(self, nu: float, cosi: float | None = None) -> bool:
        """orillas723/724: en giro rápido (~15°/ACK) el ToF lateral a la pared/isla/bloque lee 90-130 mm
        distinto de lo esperado (eco oblicuo + retraso de la lectura) y la corrección movía la pose 80-110 mm
        a media esquina: el PP volteaba el volante y se iba a la pared. La corrida limpia (725) no tuvo
        ninguna corrección > 47 mm en giro rápido."""
        ystep = getattr(C, "LOC_TURN_YAW_DEG", None)
        cap = getattr(C, "LOC_TURN_MAX_INNOV_MM", None)
        rate = getattr(C, "LOC_TURN_RATE_DPS", None)
        turning = self._yaw_rate > float(rate) if rate is not None else (ystep is not None and self._dyaw > float(ystep))
        if cap is None or not turning or abs(nu) <= float(cap):
            return False
        # orillas728-732: saliendo de la esquina el ToF casi perpendicular a la isla (cos >= 0.97) decía la verdad
        # (carro ~90 mm más afuera, hacia el verde T1) y llegaba tarde. Las malas de 723/724 eran oblicuas (cos <= 0.96).
        cos_ok = getattr(C, "LOC_TURN_COS_OK", None)
        if cosi is not None and cos_ok is not None and cosi >= float(cos_ok):
            return False
        self.n_rej += 1
        return True

    def _sign_update(self, key, mount, z, zs, ack) -> None:
        """Corrección EKF con el eco de una señal conocida (orillas162: 369 ecos cortos con señal en el cono,
        residuo mediano 11 mm; donde la pose decía 267 mm al bloque el ToF lo tenía a 30)."""
        nu = z - zs
        smax = getattr(C, "LOC_SIGN_MAX_INNOV_MM", None)
        if smax is not None and abs(nu) > float(smax):
            self.n_rej += 1   # orillas724: tL z=42 contra bloque esperado a 262 -> pose +197 mm
            return
        if self._turn_reject(nu):
            return
        if self._sign_corner_active(ack):
            cap = getattr(C, "LOC_SIGN_CORNER_MAX_INNOV_MM", None)
            if cap is not None and abs(nu) > float(cap):
                self.n_rej += 1
                return
        H = np.zeros(3)
        for j, eps in ((0, 2.0), (1, 2.0), (2, math.radians(0.5))):
            s2 = self.x.copy()
            s2[j] += eps
            z2 = self._sign_cone(s2, mount)
            if not math.isfinite(z2):
                return
            H[j] = (z2 - zs) / eps
        sig = float(getattr(C, "LOC_TOF_SIGN_SIGMA_MM", 15.0)) + 0.02 * z
        S = float(H @ self.P @ H + sig * sig)
        if nu * nu / S > 9.0:
            self.n_rej += 1
            return
        K = self.P @ H / S
        if getattr(C, "LOC_SIGN_CORNER_NO_YAW", None) and self._sign_corner_active(ack):
            keys = getattr(C, "LOC_SIGN_CORNER_KEYS", None)
            key_ok = keys is None or key in keys
            nu_min = getattr(C, "LOC_SIGN_CORNER_YAW_NU_MIN", None)
            nu_ok = nu_min is None or abs(nu) > float(nu_min)
            if key_ok and nu_ok:
                K[2] = 0.0
        dx = K * nu
        self.x = self.x + dx
        self.P = (np.eye(3) - np.outer(K, H)) @ self.P
        self.n_used += 1
        self.n_sign += 1
        self.last[key] = (round(z), round(zs))
        log_mm = getattr(C, "LOC_LOG_UPD_MM", None)
        if log_mm is not None and math.hypot(dx[0], dx[1]) >= float(log_mm):
            print(f"[LOCUPD] {key} z={z:.0f} esp={zs:.0f} nu={nu:+.0f} sup=bloque "
                  f"dx={dx[0]:+.0f} dy={dx[1]:+.0f} dh={math.degrees(dx[2]):+.2f} "
                  f"pose=({self.x[0]:.0f},{self.x[1]:.0f},{math.degrees(self.x[2]):.0f}) tc={_ack_num(ack, 'tc')}",
                  flush=True)

    def cam_update(self, feet, confirmed: dict, apply: bool, ack: str = "") -> None:
        """Conos del mapa vistos por la cámara -> corrección de pose (x, y, rumbo).
        2026-12-02: con la cámara recalibrada (52d214f4) el pie de un cono a 250-900 mm cae a ~50-60 mm de su
        asiento. Los ToF solo ven paredes/isla de lado y la deriva a lo largo de la recta llegaba a 100-150 mm en la
        vuelta 3 (760/763/765/767 rozaron W/T1 verde yendo al cajón; el frontal lo vio a 134 mm).
        apply=False: solo log [CAMLOC] (sombra) para medir sesgo/latencia antes de corregir."""
        if not feet or not confirmed or self.odom is None:
            return
        from .digital_map import feet_world
        rate = getattr(C, "LOC_TURN_RATE_DPS", None)
        if rate is not None and self._yaw_rate > float(rate):
            return
        x, y, h = float(self.x[0]), float(self.x[1]), float(self.x[2])
        seats = [(section_to_world(sec, *SEATS[st]), col) for (sec, st), col in confirmed.items() if st in SEATS]
        if not seats:
            return
        fmin = float(getattr(C, "LOC_CAM_FWD_MIN_MM", 250.0)); fmax = float(getattr(C, "LOC_CAM_FWD_MAX_MM", 900.0))
        b0 = float(getattr(C, "LOC_CAM_FWD_BIAS_MM", 0.0)); b1 = float(getattr(C, "LOC_CAM_FWD_BIAS_K", 0.0))
        sh, ch = math.sin(h), math.cos(h)
        for wx, wy, color, fwd, lat in feet_world(feet, (x, y), math.degrees(h)):
            if not (fmin <= fwd <= fmax) or abs(lat) > 600.0:
                continue
            d = sorted((math.hypot(sx - wx, sy - wy), c, sx, sy) for (sx, sy), c in seats)
            d1, c1, sx, sy = d[0]
            d2 = d[1][0] if len(d) > 1 else 1e9
            if c1 != color or d1 > float(getattr(C, "LOC_CAM_ASSOC_MM", 200.0)) or d2 < d1 + 150.0:
                continue
            m = getattr(C, "LOC_CAM_ALL_SEATS_MM", None)
            if m is not None and min((math.hypot(ax - wx, ay - wy) for ax, ay in _ALL_SEATS
                                      if math.hypot(ax - sx, ay - sy) > 1.0), default=1e9) < d1 + float(m):
                # Gemelo A2 12-03: el rojo real en S/T4 sin confirmar se asociaba al fantasma S/T2R (200 mm) y corría la pose 190 mm.
                continue
            ex, ey = sx - x, sy - y
            fe, le = ex * sh + ey * ch, ex * ch - ey * sh          # esperado en el marco del carro
            fm = fwd - (b0 + b1 * fwd)   # 764/765/767 vuelta 1: nu_fwd = -70 + 0.062*fwd (pie de cerca sale corto)
            nu = np.array([fm - fe, lat - le])
            if apply:
                Hm = np.array([[-sh, -ch, le], [-ch, sh, -fe]])
                sf = 60.0 + 0.08 * fwd; sl = 50.0 + 0.05 * fwd   # ~40 cuadros/s correlacionados: holgado
                S = Hm @ self.P @ Hm.T + np.diag([sf * sf, sl * sl])
                if float(nu @ np.linalg.solve(S, nu)) > 9.21:
                    self.n_rej += 1
                    continue
                K = self.P @ Hm.T @ np.linalg.inv(S)
                dx = K @ nu
                self.x = self.x + dx
                self.P = (np.eye(3) - K @ Hm) @ self.P
                self.n_used += 1
                x, y, h = float(self.x[0]), float(self.x[1]), float(self.x[2])
                sh, ch = math.sin(h), math.cos(h)
            self._camlog = getattr(self, "_camlog", 0) + 1
            if self._camlog % 5 == 1 or (apply and math.hypot(dx[0], dx[1]) >= 15.0):
                print(f"[CAMLOC] {color[0]} f={fwd:.0f} l={lat:+.0f} esp=({fe:.0f},{le:+.0f}) nu=({nu[0]:+.0f},{nu[1]:+.0f}) "
                      f"d1={d1:.0f} d2={d2:.0f} vel={_ack_num(ack, 'vel')} tc={_ack_num(ack, 'tc')}"
                      + (f" -> dx={dx[0]:+.0f} dy={dx[1]:+.0f} dh={math.degrees(dx[2]):+.2f}" if apply else ""), flush=True)

    def shift(self, dx: float, dy: float) -> None:
        """Cambio de marco (arranque ciego resuelto): la pose se corre (dx, dy)."""
        self.x[0] += dx
        self.x[1] += dy

    # Transformación odometría -> tapete para el ESP.
    def transform(self):
        if self.odom is None:
            return None
        px, py, yaw = self.odom
        th = math.degrees(self.x[2]) + yaw
        r = math.radians(th)
        fx, fy = math.sin(r), math.cos(r)
        lx, ly = -math.cos(r), math.sin(r)
        tx = self.x[0] - (px * fx + py * lx)
        ty = self.x[1] - (px * fy + py * ly)
        return tx, ty, th

    def pose(self, ack: str | None = None):
        """Pose actual, o proyección odométrica al ACK nuevo sin modificar el filtro."""
        if ack and self.odom is not None:
            px, py, yaw = (_ack_num(ack, key) for key in ("px", "py", "yaw"))
            if px is not None and py is not None and yaw is not None:
                tx, ty, th = self.transform()
                r = math.radians(th)
                sin_th, cos_th = math.sin(r), math.cos(r)
                return (tx + px * sin_th - py * cos_th, ty + px * cos_th + py * sin_th,
                        (th - yaw) % 360.0)
        return float(self.x[0]), float(self.x[1]), math.degrees(self.x[2]) % 360.0

    def _slip_scale(self, ds: float, dyaw: float) -> float:
        """Llantas patinando: con el volante girado el rumbo TIENE que cambiar al avanzar (a tope R 134 mm:
        ~0.43°/mm). orillas769/771: atorado contra la madera al salir del cajón, el odómetro sumó 418 mm con el
        rumbo fijo (14°) y el frontal en 11 cm; el carro se creyó 42 cm adelante, giró antes y chocó.
        Ventana de ~LOC_SLIP_WIN_MM: si el giro medido es < LOC_SLIP_RATIO del esperado, el avance no cuenta."""
        ests = getattr(C, "LOC_SLIP_ESTS", None)
        ack = getattr(self, "_slip_ack", "") or ""
        m = re.search(r"(?:^|,)est=([A-Z])", ack)
        if not ests or not m or m.group(1) not in ests or ds <= 0.0:
            self._slip_win = []
            return 1.0
        srv = _ack_num(ack, "srv")
        if srv is None:
            return 1.0
        # El srv es el mando: las llantas tardan ~0.1 s en llegar de tope a tope (770: 2.0-2.1 s parecía patinaje).
        prev_srv = getattr(self, "_slip_srv", None)
        self._slip_srv = srv
        if prev_srv is not None and abs(srv - prev_srv) > 20.0:
            self._slip_win = []
            self._slip_settle = float(getattr(C, "LOC_SLIP_SETTLE_MM", 60.0))
        settle = getattr(self, "_slip_settle", 0.0)
        if settle > 0.0:
            self._slip_settle = settle - ds
            return 1.0
        center = float(getattr(C, "LOC_SLIP_SERVO_CENTER", 85.0))
        wheel = max(-1.0, min(1.0, (srv - center) / float(C.SERVO_FULL_LOCK_CMD_DEG))) * float(C.MAX_WHEEL_STEER_DEG)
        exp = math.degrees(ds * math.tan(math.radians(abs(wheel))) / float(C.WHEELBASE_MM))
        win = getattr(self, "_slip_win", [])
        win.append((ds, dyaw, exp))
        tot = 0.0
        for i in range(len(win) - 1, -1, -1):
            tot += win[i][0]
            if tot >= float(getattr(C, "LOC_SLIP_WIN_MM", 80.0)):
                win = win[i:]
                break
        self._slip_win = win
        se = sum(w[2] for w in win)
        so = sum(w[1] for w in win)
        if se < float(getattr(C, "LOC_SLIP_MIN_EXP_DEG", 15.0)):
            return 1.0
        ratio = so / se
        if ratio >= float(getattr(C, "LOC_SLIP_RATIO", 0.35)):
            return 1.0
        self.slip_mm = getattr(self, "slip_mm", 0.0) + ds * (1.0 - ratio)
        n = getattr(self, "_slip_n", 0) + 1
        self._slip_n = n
        if n % 10 == 1:
            print(f"[SLIP] patinando: giro {so:.1f}° de {se:.1f}° esperados en {tot:.0f} mm (srv {srv:.0f}); "
                  f"descontados {self.slip_mm:.0f} mm", flush=True)
        return max(0.0, ratio)

    def _odom_yaw_advance(self, now, yaw, lag_s):
        """Estima el giro que falta en la odometría integrada con yaw retrasado."""
        history = self._odom_yaw_history
        window_s = 0.06
        if history and now - history[-1][0] > 0.15:
            history.clear()
        history.append((now, yaw))
        while len(history) > 1 and history[1][0] <= now - window_s:
            history.popleft()
        t0, y0 = history[0]
        if now - t0 < window_s:
            return 0.0
        dyaw = (yaw - y0 + 180.0) % 360.0 - 180.0
        return math.radians(dyaw * lag_s / (now - t0))

    def _predict(self, px, py, yaw, yaw_advance=0.0):
        if self.odom is None:
            self.odom = (px, py, yaw)
            return
        p0x, p0y, y0 = self.odom
        dpx, dpy = px - p0x, py - p0y
        k = self._slip_scale(math.hypot(dpx, dpy), abs((yaw - y0 + 180.0) % 360.0 - 180.0))
        if k < 1.0:
            dpx, dpy = dpx * k, dpy * k
        # incremento de odometría al tapete con la transformación actual
        th = self.x[2] + math.radians(y0) - yaw_advance
        fx, fy = math.sin(th), math.cos(th)
        lx, ly = -math.cos(th), math.sin(th)
        self.x[0] += dpx * fx + dpy * lx
        self.x[1] += dpx * fy + dpy * ly
        self.x[2] -= math.radians(yaw - y0)
        self.odom = (px, py, yaw)
        ds = math.hypot(dpx, dpy)
        dyaw = abs(yaw - y0)
        q_xy = (0.02 * ds) ** 2 + 0.2
        # 2026-11-09: el (2 %·ds)² por paso crece como raíz del recorrido (σ ~6 mm en 2 m), y el
        # error real del carro es sistemático (~19 cm en la recta norte de la 13:49). Con P tan chica
        # el gate de 3σ tiraba TODAS las lecturas laterales buenas y la pose nunca se corregía.
        # LOC_Q_XY_PER_MM: varianza (mm²) que se suma por mm recorrido (2 -> σ ~65 mm en 2 m sin paredes).
        q_lin = getattr(C, "LOC_Q_XY_PER_MM", None)
        if q_lin is not None:
            q_xy += float(q_lin) * ds
        q_th = (math.radians(0.6) * ds / 1000.0) ** 2 + (math.radians(0.01) * dyaw) ** 2 + math.radians(0.01) ** 2
        # Error de rumbo -> error de posición al avanzar: w = R(θ+yaw0)·Δp,
        # ∂wx/∂θ = wy, ∂wy/∂θ = -wx.
        wx = dpx * fx + dpy * lx
        wy = dpx * fy + dpy * ly
        F = np.eye(3)
        F[0, 2] = wy
        F[1, 2] = -wx
        self.P = F @ self.P @ F.T + np.diag([q_xy, q_xy, q_th])

    def _expect(self, state, mount, kind_sensor, segs=None):
        """Distancia esperada (mm), tipo de superficie y |cos| de incidencia."""
        x, y, h = state
        right, fwd, ddeg = mount
        ox = x + fwd * math.sin(h) + right * math.cos(h)
        oy = y + fwd * math.cos(h) - right * math.sin(h)
        offs = _US_OFFS if kind_sensor == "us" else _TOF_OFFS
        ang = h + np.radians(ddeg + offs)
        dirs = np.stack([np.sin(ang), np.cos(ang)], 1)
        orig = np.broadcast_to(np.array([ox, oy]), dirs.shape)
        d, k, c = raycast(orig, dirs, self.segs if segs is None else segs)
        if kind_sensor == "us":
            inc_ok = (k == _SIGN) | (np.degrees(np.arccos(np.clip(c, 0, 1))) <= _US_MAX_INC)
            d = np.where(inc_ok, d, np.inf)
        i = int(np.argmin(d))
        return float(d[i]), int(k[i]), float(c[i])

    def _occlusion(self, mount, expected, reading):
        """Error del eco respecto a la primera cara de obstáculo visible en cada rayo."""
        x, y, h = self.x
        right, fwd, angle = mount
        origin = (x + fwd * math.sin(h) + right * math.cos(h),
                  y + fwd * math.cos(h) - right * math.sin(h))
        angles = h + math.radians(angle) + _TOF_CONE_OFFS
        dirs = np.column_stack((np.sin(angles), np.cos(angles)))
        distances, surfaces, _ = raycast(
            np.broadcast_to(origin, dirs.shape), dirs, self.occlusion_segs, expected)
        obstacle = (surfaces == _SIGN) | (surfaces == _BARRIER)
        if not np.any(obstacle):
            return math.inf
        return float(np.min(np.abs(distances[obstacle] - reading)))

    def _lat_persist(self, key, kind, surf, z, nu, race, race_tc) -> bool:
        """tL/tR fuera del gate que dice lo mismo durante LOC_REANCHOR_LAT_TRAVEL_MM de avance: una señal (50 mm)
        no dura tanto en el cono, es la pared/isla y la pose va corrida (gemelo acomodo 4: cajón 246 mm mal,
        tL 55 vs esperado ~255 tirado 5 s hasta chocar E/T1)."""
        trav = getattr(C, "LOC_REANCHOR_LAT_TRAVEL_MM", None)
        # Sin tope de giro: el mismo nu (± SPREAD) a lo largo de 250 mm ya excluye la vuelta (y _yaw_rate usa reloj de pared).
        if (trav is None or not race or race_tc is None or race_tc < 1 or kind != "tof" or key not in ("tL", "tR")
                or surf not in (_WALL, _ISLAND) or z > 400.0 or abs(nu) > 350.0):
            self._rej_lat.pop(key, None)
            return False
        hist = self._rej_lat.setdefault(key, [])
        if hist and (abs(nu - hist[0][2]) > float(getattr(C, "LOC_REANCHOR_SPREAD_MM", 40.0))
                     or (nu > 0) != (hist[0][2] > 0)):
            hist.clear()
        hist.append((float(self.x[0]), float(self.x[1]), nu))
        return math.hypot(hist[-1][0] - hist[0][0], hist[-1][1] - hist[0][1]) >= float(trav)

    def _shifted_segs(self, dx: float, dy: float):
        """Mapa visto desde un carro corrido (dx, dy): las maderas se corren con él."""
        a, b, k = self.segs
        m = (k == _BARRIER)[:, None]
        sv = np.array([dx, dy])
        return a + m * sv, b + m * sv, k

    def update_maneuver(self, ack: str) -> None:
        """ToF de maniobra para el visor: corrige posición y conserva rumbo IMU."""
        px, py, yaw = (_ack_num(ack, key) for key in ("px", "py", "yaw"))
        if px is None or py is None or yaw is None or self.odom == (px, py, yaw):
            return
        self._predict(px, py, yaw)
        a, b, surface = self.segs
        # La U de parking usa estado E y pnf 20..27 en el firmware actual.
        phase = _ack_num(ack, "pnf")
        turning = ",est=G," in ack or (phase is not None and 20 <= phase <= 27)
        h = self.x[2]
        fwd = np.array([math.sin(h), math.cos(h)])
        right = np.array([fwd[1], -fwd[0]])
        for key, name, _, kind in _SENSORS:
            if kind != "tof":
                continue
            z = _ack_num(ack, key)
            if z is None or z <= 0.0:
                continue
            if key == "tF":
                z -= C.LOC_MANEUVER_FRONT_OFFSET_MM
            limit = C.LOC_TOF_MAX_MM.get(key, 240.0)
            if not 20.0 <= z <= limit:
                continue
            lateral, longitudinal, angle = C.SENSOR_MOUNTS[name]
            origin = self.x[:2] + longitudinal * fwd + lateral * right
            rad = h + math.radians(angle)
            direction = np.array([math.sin(rad), math.cos(rad)])
            (expected,), (j,), (u,), (cosi,) = raycast(
                origin[None, :], direction[None, :], self.segs, face=True)
            if (surface[j] not in (_WALL, _BARRIER) or cosi <= math.cos(math.radians(35.0))
                    or not 20.0 <= expected <= limit):
                continue
            if surface[j] == _WALL and key in ("tL", "tR") and not turning and expected > 180.0:
                continue  # durante el escaneo, la madera puede tapar parte del eco lejano
            if surface[j] == _BARRIER and expected > 200.0:
                continue
            cone = rad + np.radians([-7.0, 7.0])
            rim = np.column_stack((np.sin(cone), np.cos(cone)))
            _, faces, _, _ = raycast(np.broadcast_to(origin, rim.shape), rim, self.segs, face=True)
            if np.any(faces != j):
                continue
            edge = b[j] - a[j]
            # Al borde, el cono del ToF puede mezclar la cara y el fondo.
            length = np.linalg.norm(edge)
            if min(u, 1.0 - u) * length < min(0.35 * length, max(12.0, 0.08 * expected)):
                continue
            normal = np.array([edge[1], -edge[0]])
            if surface[j] == _BARRIER and key != "tF" and normal @ self.park_axis != 0.0:
                # Las caras cuyo plano depende de w0 requieren el frontal calibrado.
                continue
            H = np.zeros(3)
            H[:2] = -normal / (direction @ normal)
            sigma = (C.LOC_MANEUVER_WOOD_SIGMA_MM if surface[j] == _BARRIER else 12.0) + 0.02 * z
            innovation = z - expected
            variance = float(H @ self.P @ H + sigma ** 2)
            if abs(innovation) > C.LOC_MANEUVER_MAX_INNOV_MM or innovation ** 2 > 9.0 * variance:
                self.n_rej += 1
                continue
            gain = self.P @ H / variance
            gain[2] = 0.0
            gain *= 0.25  # varios ACK pueden llevar ecos del mismo intervalo de muestreo
            self.x += gain * innovation
            residual = np.eye(3) - np.outer(gain, H)
            self.P = residual @ self.P @ residual.T + sigma ** 2 * np.outer(gain, gain)
            self.n_used += 1
            self.last[key] = (round(z), round(expected))

    def update(self, ack: str | None, correct: bool = True, shifts=None) -> None:
        """Predicción con la odometría del ACK; con correct, corrección con sensores.

        shifts: corrimientos (dx, dy) posibles de la pose (arranque ciego sin
        resolver): solo se usa una lectura si su valor esperado no cambia con
        ellos (pared lateral, madera del cajón), nunca la pared del fondo."""
        if not ack:
            return
        px, py, yaw = _ack_num(ack, "px"), _ack_num(ack, "py"), _ack_num(ack, "yaw")
        if px is None or py is None or yaw is None:
            return
        if self.odom is not None and (px, py, yaw) == self.odom:
            return                      # ACK repetido: nada nuevo
        self._slip_ack = ack
        advance = 0.0
        lag_s = C.LOC_ODOM_YAW_LAG_S
        if lag_s > 0.0:
            tc_odom = _ack_num(ack, "tc")
            tcs = C.LOC_ODOM_YAW_LAG_TC   # None = todas las esquinas
            if tcs is None or (tc_odom is not None and tcs[0] <= tc_odom <= tcs[1]):
                advance = self._odom_yaw_advance(time.monotonic(), yaw, lag_s)
            else:
                self._odom_yaw_history.clear()
        self._predict(px, py, yaw, advance)
        self._dyaw = abs(yaw - self._prev_ack_yaw) if self._prev_ack_yaw is not None else 0.0
        self._prev_ack_yaw = yaw
        # orillas756: llegan ~60 ACK/s, a 120 °/s son 2° por ACK y la compuerta de 8°/ACK nunca se abrió (corrección de
        # 88 mm a media esquina E->N, el PP volteó a la derecha y se fue a la pared). Tasa por tiempo, no por ACK.
        now = time.monotonic()
        if self._rate_ref is None:
            self._rate_ref = (now, yaw)
        elif now - self._rate_ref[0] >= 0.1:
            d = abs((yaw - self._rate_ref[1] + 180.0) % 360.0 - 180.0)
            self._yaw_rate = d / (now - self._rate_ref[0]) if now - self._rate_ref[0] < 0.5 else 0.0
            self._rate_ref = (now, yaw)
        if not correct:
            return
        sin_us = getattr(C, "US_DESDE_TOF", False)
        tol = C.LOC_RACE_TOF_OCCLUSION_MM
        race_tc = _ack_num(ack, "tc") if tol is not None else None
        race = shifts is None and race_tc is not None and -1 <= race_tc < 12
        pair_bad = False
        pair_tol = getattr(C, "LOC_L23_PAIR_TOL_MM", None)
        tc = _ack_num(ack, "tc") if pair_tol is not None else None
        if tc is not None and 3 <= tc < 12:
            zl, zr = _ack_num(ack, "tL"), _ack_num(ack, "tR")
            if zl is not None and zr is not None and 20 <= zl <= 800 and 20 <= zr <= 800:
                el, sl, cl = self._expect(self.x, C.SENSOR_MOUNTS["tof_left"], "tof")
                er, sr, cr = self._expect(self.x, C.SENSOR_MOUNTS["tof_right"], "tof")
                # Between parallel island/outer walls their summed range is
                # independent of lateral pose. A short echo must not move it.
                pair_bad = ({sl, sr} == {_WALL, _ISLAND}
                            and min(cl, cr) >= math.cos(math.radians(35.0))
                            and abs((zl + zr) - (el + er)) > float(pair_tol))
                if pair_bad:
                    print(f"[LOC] par lateral incompatible medido={zl+zr:.0f} "
                          f"esperado={el+er:.0f}", flush=True)
        for key, mname, scale, kind in _SENSORS:
            if pair_bad and key in ("tL", "tR"):
                continue
            if kind == "us" and sin_us:
                continue   # dL/dR/dF son los mismos ToF (config.US_DESDE_TOF)
            raw = _ack_num(ack, key)
            if raw is None or raw <= 0:
                continue
            z = raw * scale
            tfw = getattr(C, "LOC_TF_WALL_MAX_MM", None)
            tf_wall = False
            if key == "tF":
                self._tf_n += 1
                tc_tf = _ack_num(ack, "tc")
                tf_wall = (tfw is not None and shifts is None and tc_tf is not None
                           and 3 <= tc_tf <= 11 and z <= float(tfw))
            prev = self._prev_z.get(key)
            self._prev_z[key] = z
            jump = getattr(C, "LOC_SENSOR_JUMP_MM", None)
            if jump is not None and prev is not None and abs(z - prev) > float(jump):
                continue   # primera lectura tras un salto: puede ser eco de transición
            if kind == "us" and (z < 30.0 or z > 1500.0):
                continue
            tmax = float(getattr(C, "LOC_TOF_MAX_MM", {}).get(key, 240.0))
            if kind == "tof" and (z < 20.0 or (z > tmax and not tf_wall)):
                continue
            mount = C.SENSOR_MOUNTS[mname]
            smax = getattr(C, "LOC_TOF_SIGN_MAX_MM", None)
            if (smax is not None and kind == "tof" and key in ("tL", "tR") and self.anchor_segs is not None
                    and not shifts and z <= float(smax)):
                zs = self._sign_cone(self.x, mount)
                if zs <= float(smax):
                    # Pared/isla/madera sin señales: con la señal en el rayo central la "pared" era la señal misma
                    # (zs == zw) y el eco se tiraba justo en las pasadas pegadas (orillas164 S/X2: z=29 esperado 105).
                    a_, b_, k_ = self.segs
                    m_ = k_ != _SIGN
                    zw = self._expect(self.x, mount, kind, (a_[m_], b_[m_], k_[m_]))[0]
                    # La señal queda delante de la pared en el cono y la lectura se parece más a ella que a la pared.
                    if zs < zw - 60.0 and abs(z - zs) < abs(z - zw):
                        self._sign_update(key, mount, z, zs, ack)
                        continue
            zh, surf, cosi = self._expect(self.x, mount, kind)
            lat_forced = False
            if (surf == _SIGN and race and kind == "tof" and key in ("tL", "tR")
                    and self.occlusion_segs is not self.segs):
                # El rayo pega en un asiento sin resolver ("?"): si la lectura repite contra la pared/isla a lo largo
                # de LOC_REANCHOR_LAT_TRAVEL_MM no hay señal ahí (mide 50 mm) y se usa contra la pared/isla.
                zk, sk, ck = self._expect(self.x, mount, kind, self.occlusion_segs)
                if (sk in (_WALL, _ISLAND) and math.isfinite(zk)
                        and self._lat_persist(key, kind, sk, z, z - zk, race, race_tc)):
                    zh, surf, cosi, lat_forced = zk, sk, ck, True
            if surf not in (_WALL, _ISLAND) or not math.isfinite(zh):
                continue
            far_exp = (kind == "tof" and getattr(C, "LOC_TOF_EXPECT_GATE", False)
                       and zh > float(getattr(C, "LOC_TOF_EXPECT_MAX_MM", {}).get(key, tmax)))
            # tF más allá del tope normal: solo contra la pared exterior casi de frente (orillas673)
            far_tf = tf_wall and (z > tmax or far_exp)
            if far_tf and (surf != _WALL or cosi < math.cos(math.radians(20.0))):
                continue
            if far_exp and not far_tf:
                continue   # la superficie queda más lejos que el rango útil: la lectura puede venir saturada
            edge_d = getattr(C, "LOC_EDGE_ALONG_MM", None)
            if edge_d is not None and not shifts and kind == "tof" and key in ("tL", "tR"):
                fx, fy = math.sin(self.x[2]), math.cos(self.x[2])
                edge_bad = False
                for s in (-float(edge_d), float(edge_d)):
                    st = self.x.copy()
                    st[0] += s * fx
                    st[1] += s * fy
                    z2, surf2, _c2 = self._expect(st, mount, kind)
                    if surf2 != surf or not math.isfinite(z2) or abs(z2 - zh) > 25.0:
                        edge_bad = True
                        break
                if edge_bad:
                    self.n_rej += 1
                    continue   # cerca del borde de la cara (punta de isla): el cono puede ver más allá
            if shifts:
                stable = True
                for dx, dy in shifts:
                    st = self.x.copy()
                    st[0] += dx
                    st[1] += dy
                    z2, surf2, _c2 = self._expect(st, mount, kind, self._shifted_segs(dx, dy))
                    if surf2 != surf or not math.isfinite(z2) or abs(z2 - zh) > 8.0:
                        stable = False
                        break
                if not stable:
                    continue
            if kind == "tof" and cosi < math.cos(math.radians(float(getattr(C, "LOC_TOF_MAX_INC_DEG", 35.0)))):
                continue
            # Jacobiano numérico
            H = np.zeros(3)
            ok = True
            for j, eps in ((0, 2.0), (1, 2.0), (2, math.radians(0.5))):
                s2 = self.x.copy()
                s2[j] += eps
                z2, surf2, _c = self._expect(s2, mount, kind)
                if surf2 != surf or not math.isfinite(z2):
                    ok = False
                    break
                H[j] = (z2 - zh) / eps
            if not ok:
                continue
            sig = (8.0 + 0.01 * z) if kind == "us" else (6.0 + 0.01 * z)
            far0 = getattr(C, "LOC_TOF_FAR_FROM_MM", None)
            if kind == "tof" and far0 is not None and z > float(far0):
                sig += float(getattr(C, "LOC_TOF_FAR_SIGMA_PER_MM", 0.0)) * (z - float(far0))
            R = sig * sig
            nu = z - zh
            if kind == "tof" and self._turn_reject(nu, cosi):
                self._rej.pop(key, None)
                continue
            obl_deg = getattr(C, "LOC_TOF_OBLIQUE_DEG", None)
            obl_nu = getattr(C, "LOC_TOF_OBLIQUE_MAX_NU_MM", None)
            if (kind == "tof" and obl_deg is not None and obl_nu is not None
                    and cosi < math.cos(math.radians(float(obl_deg))) and nu < -float(obl_nu)):
                self._rej.pop(key, None)
                self.n_rej += 1
                continue   # eco oblicuo mucho más corto que lo esperado: no informa la pose (orillas243/252)
            S = float(H @ self.P @ H + R)
            # El eco corto compatible con un obstáculo no informa sobre la pared ni
            # debe alimentar su historial de reanclaje.
            if (race and kind == "tof" and nu < -35.0
                    and self._occlusion(mount, zh, z) <= tol):
                self._rej.pop(key, None)
                self.n_rej += 1
                continue
            if far_tf:
                # orillas825: a media esquina (BNO ~90°/s, volante a tope) 3 tF ralos en 0.7 s (410/385/440, rumbo
                # 63°->97°) pasaron como "pared de frente" y reanclaron la pose +232 mm a lo largo; el carro giró
                # antes y se metió a la esquina de la isla. En giro el tF lejano no reancla (ni con cos alto) y
                # el historial se vacía para no juntar lecturas de antes y después del giro.
                rate = getattr(C, "LOC_TURN_RATE_DPS", None)
                if getattr(C, "LOC_TF_WALL_NO_TURN", False) and rate is not None and self._yaw_rate > float(rate):
                    self._rej.pop("tFwall", None)
                    self.n_rej += 1
                    continue
                # 3 lecturas tF seguidas, mismo signo, poca dispersión: un eco suelto no mueve la pose
                hist = self._rej.setdefault("tFwall", [])
                hist.append((self._tf_n, nu))
                del hist[:-3]
                nus = [h[1] for h in hist]
                if not (len(hist) == 3 and hist[-1][0] - hist[0][0] == 2
                        and max(nus) - min(nus) <= float(getattr(C, "LOC_REANCHOR_SPREAD_MM", 40.0))
                        and (min(nus) > 0 or max(nus) < 0)
                        and max(map(abs, nus)) <= 300.0):   # deriva real 170-200 mm; más es un obstáculo de frente (gemelo nu -1651)
                    self.n_rej += 1
                    continue
                self.n_tf_wall += 1
                print(f"[LOC] tF pared z={z:.0f} esperado={zh:.0f} nu={nu:+.0f} "
                      f"gate3s={'reancla' if nu * nu / S > 9.0 else 'pasa'} pose=({self.x[0]:.0f},{self.x[1]:.0f})", flush=True)
            if nu * nu / S > 9.0:                  # 3 sigma
                # Reanclaje: si el mismo sensor sigue diciendo lo mismo varias lecturas seguidas
                # (cajón mal fijado: la pose va ~40 cm corrida y el gate tiraba justo la lectura
                # que la arreglaba), se abre la P y se acepta.
                n_re = getattr(C, "LOC_REANCHOR_N", None)
                hist = self._rej.setdefault(key, [])
                hist.append(nu)
                del hist[:-int(n_re or 1)]
                lat_ok = lat_forced or self._lat_persist(key, kind, surf, z, nu, race, race_tc)
                if not far_tf and not lat_ok and not (n_re and len(hist) >= int(n_re) and surf == _WALL
                        and max(hist) - min(hist) <= float(getattr(C, "LOC_REANCHOR_SPREAD_MM", 40.0))
                        and (min(hist) > 0 or max(hist) < 0)):
                    self.n_rej += 1
                    continue
                pm = float(getattr(C, "LOC_REANCHOR_P_MM", 400.0))
                self.P[:2, :2] += np.eye(2) * pm * pm
                S = float(H @ self.P @ H + R)
                self.n_reanchor += 1
                print(f"[LOC] reancla {key} nu={nu:+.0f} z={z:.0f} esperado={zh:.0f} "
                      f"pose=({self.x[0]:.0f},{self.x[1]:.0f})", flush=True)
            self._rej.pop(key, None)
            self._rej_lat.pop(key, None)
            K = self.P @ H / S
            dx = K * nu
            self.x = self.x + dx
            self.P = (np.eye(3) - np.outer(K, H)) @ self.P
            self.n_used += 1
            self.last[key] = (round(z), round(zh))
            log_mm = getattr(C, "LOC_LOG_UPD_MM", None)
            if log_mm is not None and math.hypot(dx[0], dx[1]) >= float(log_mm):
                print(f"[LOCUPD] {key} z={z:.0f} esp={zh:.0f} nu={nu:+.0f} "
                      f"sup={'pared' if surf == _WALL else 'isla'} cos={cosi:.2f} "
                      f"dx={dx[0]:+.0f} dy={dx[1]:+.0f} dh={math.degrees(dx[2]):+.2f} "
                      f"pose=({self.x[0]:.0f},{self.x[1]:.0f},{math.degrees(self.x[2]):.0f}) tc={_ack_num(ack, 'tc')}",
                      flush=True)
