"""
Mapa digital vacío del tapete.

El carro sabe el cajón y el sentido. La altura en la recta sale del sonar
frontal (pared de adelante) y del ToF de atrás (pared de atrás, solo cuando
está cerca: la pared negra se apaga a ~25 cm). Entre medias se arrastra con
la odometría del ACK.

La cámara no dibuja la línea. Solo vota en cuál de los 6 asientos de la
recta (T1 T2 T3 T4 X1 X2) cayó la lata. Una recta solo puede quedar como
una carta del sorteo WRO. Confirmado el asiento, la lata se queda en ese punto. Solo salta a otro
de los 6 si la vista cae mucho más cerca de ese. La línea es el centro del
carril corrido al lado de paso: verde a la izquierda, rojo a la derecha.
"""

from __future__ import annotations

import functools
import math

import cv2
import numpy as np

from . import config as C
from .wro_field import (
    CARDS,
    INNER_HALF_MM,
    OUTER_HALF_MM,
    PARK_W_MAX,
    PARK_W_MIN,
    PARKING_FORBIDDEN_SEATS,
    SEATS,
    SECTIONS_CW,
    _barrier_corners,
    orange_segments,
    _heading,
    section_to_world,
    stall_start_xy,
)

_LANE_MM = 1000.0
_SPAN_MM = OUTER_HALF_MM * 2.0          # pared a pared, 3000
_FRONT_MOUNT_MM = C.SENSOR_MOUNTS["us_front"][1]    # sonar frontal, desde el eje trasero
_REAR_MOUNT_MM = -C.SENSOR_MOUNTS["tof_rear"][1]    # ToF trasero, detrás del eje
# La hoja BEV nace en el eje delantero; la pose del mapa es el eje trasero.
_BEV_AHEAD_MM = float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0))
_VOTE_MAX_DEG = float(getattr(C, "DIGITAL_MAP_VOTE_MAX_BEARING_DEG", 90.0))
_VOTE_MISALIGN_DEG = float(getattr(C, "DIGITAL_MAP_VOTE_SIDE_MISALIGN_DEG", 25.0))
_VOTE_TAN_MAX = math.tan(math.radians(_VOTE_MAX_DEG)) if _VOTE_MAX_DEG < 89.0 else float("inf")
_CAM_AHEAD_MM = float(getattr(C, "CAMERA_FWD_MM", 140.0))  # cámara, desde el eje trasero
# El pie de la lata es la cara que mira a la cámara; el centro queda detrás.
_FOOT_TO_CENTER_MM = float(getattr(C, "SIGN_FOOT_TO_CENTER_MM", 25.0))
# Sonar lateral derecho (der, adelante) desde el eje trasero; el izquierdo es espejo.
_US_SIDE_MOUNT = (abs(C.SENSOR_MOUNTS["us_right"][0]), C.SENSOR_MOUNTS["us_right"][1])
# La isla ocupa este tramo del along de cada recta (pared de atrás = 0).
_ISLAND_A0 = OUTER_HALF_MM - INNER_HALF_MM
_ISLAND_A1 = OUTER_HALF_MM + INNER_HALF_MM
# _wall_fix: rumbo máx. contra la recta, compuerta, ganancia y tope por frame.
_WALL_FIX_MAX_DEG = 12.0
_WALL_GATE_MM = 150.0
_WALL_GAIN = 0.3
_WALL_STEP_MM = 20.0
_WALL_STRONG_STEP_MM = 10.0
# Rumbo por pendiente de pared: tramo mínimo, ganancia y tope por ventana.
_YAW_WIN_MM = 400.0
_YAW_GAIN = 0.6
_YAW_STEP_DEG = 3.0
_REAR_WALL_MAX_MM = 250.0               # pared negra, el ToF no ve más lejos
_CLEAR_MM = 130.0                       # del centro de la lata al centro del carro
_LAT_CAP_MM = 220.0
_SEAT_GATE_MM = 160.0
_VOTES = 4
_STEP_MM = 80.0
# Radio del redondeo de la esquina que dobla el PP (verde en la boca).
_KNEE_MM = 260.0
# Hasta dónde se confía en que la lata vista es la confirmada (ver _pull_known).
_PULL_GATE_MM = 170.0
_COL = {"T4": "L", "T2": "L", "X2": "M", "X1": "M", "T3": "R", "T1": "R"}
# Cada carta ocupa uno de estos conjuntos. Ninguna mezcla dos asientos de
# la misma columna, ni tres latas, ni X1/X2 con otra lata.
_CARD_SEAT_SETS = list({frozenset(s for s, _c in card) for card in CARDS})
# Hay que ver la lata mucho más cerca del otro asiento para soltar el actual.
_JUMP_MM = 120.0


def _ack_num(ack: str | None, key: str) -> float | None:
    if not ack:
        return None
    idx = ack.find(key + "=")
    if idx < 0:
        return None
    try:
        return float(ack[idx + len(key) + 1:].split(",")[0])
    except ValueError:
        return None


@functools.cache
def _lane_axes(section: str, direction: str) -> tuple[float, float, float, float, float, float, float]:
    """(h, fx, fy, rx, ry, ox, oy) del carril: _lane_pose se llama decenas de veces por frame."""
    h = _heading(section, direction)
    rad = math.radians(h)
    fx, fy = math.sin(rad), math.cos(rad)
    rx, ry = math.cos(rad), -math.sin(rad)
    # Centro del carril en la pared de atrás.
    centers = {"N": (0.0, _LANE_MM), "E": (_LANE_MM, 0.0),
               "S": (0.0, -_LANE_MM), "W": (-_LANE_MM, 0.0)}
    cx, cy = centers[section]
    return h, fx, fy, rx, ry, cx - fx * OUTER_HALF_MM, cy - fy * OUTER_HALF_MM


def _lane_pose(section: str, direction: str, along_mm: float, lat_mm: float) -> tuple[float, float, float]:
    """along: mm desde la pared de atrás. lat: + a la derecha del sentido."""
    h, fx, fy, rx, ry, ox, oy = _lane_axes(section, direction)
    x = ox + fx * along_mm + rx * lat_mm
    y = oy + fy * along_mm + ry * lat_mm
    return x, y, h


def feet_world(feet, pose_xy, heading_deg):
    """Pies de latas (bev_x, bev_y, color) -> (x, y, color, adelante, lateral) en el
    tapete, con la pose del eje trasero. Misma proyección que DigitalMap._vote."""
    out = []
    px, py = pose_xy
    h = math.radians(heading_deg)
    for bx, by, color in feet or ():
        if color not in ("Red", "Green"):
            continue
        lat = (bx - C.ROBOT_BEV_X) * C.MM_PER_PX
        fwd = (C.ROBOT_BEV_Y - by) * C.MM_PER_PX
        if fwd < 80.0 or fwd > 2200.0 or abs(lat) > 1400.0:
            continue
        fwd += _BEV_AHEAD_MM
        ray = math.hypot(fwd - _CAM_AHEAD_MM, lat)
        if ray > 1e-6:
            fwd += _FOOT_TO_CENTER_MM * (fwd - _CAM_AHEAD_MM) / ray
            lat += _FOOT_TO_CENTER_MM * lat / ray
        wx = px + fwd * math.sin(h) + lat * math.cos(h)
        wy = py + fwd * math.cos(h) - lat * math.sin(h)
        out.append((wx, wy, color, fwd, lat))
    return out


@functools.cache
def _seat_world(section: str) -> tuple[tuple[str, float, float], ...]:
    return tuple((sid, *section_to_world(section, h, w)) for sid, (h, w) in SEATS.items())


@functools.cache
def _lane_frame(section: str, direction: str) -> tuple[float, float, float, float]:
    """(x0, y0, sin, cos) del origen del carril: lo pide _section_frame cientos de veces por frame."""
    x0, y0, h = _lane_pose(section, direction, 0.0, 0.0)
    rad = math.radians(h)
    return x0, y0, math.sin(rad), math.cos(rad)


class DigitalMap:
    def __init__(self) -> None:
        # Sentido de carrera: None = sin decidir hasta que el ESP lo reporte
        # (dir= del ACK, ver runtime_nuevo._update_digital y set_direction).
        # "CW"/"CCW" en config lo fuerza desde el arranque (el twin inyecta
        # la verdad del campo así, salvo DIGITAL_MAP_INJECT_TRUTH=0).
        d = getattr(C, "DIGITAL_MAP_DIRECTION", None)
        self.direction: str | None = d if d in ("CW", "CCW") else None
        # Recta del cajón = marco del mapa, no un dato del campo: el tapete es
        # simétrico a 90° (section_to_world, latas y cintas solo rotan), así
        # que con el carro real basta una convención fija.
        self.parking = str(getattr(C, "DIGITAL_MAP_PARKING", "W"))
        self.section = self.parking
        # w0 del cajón en su recta. El programa oficial lo pone en 1000, pero
        # los jueces lo pueden correr. Arranque ciego (modo ruta): se supone el
        # más atrás en el sentido de carrera y route_mode lo corrige con los
        # sonares (start_fix.py); mientras tanto lo que ve la cámara se guarda
        # (_deferred) y se vota al corregir, ya con la pose buena.
        self.blind = bool(getattr(C, "ROUTE_FOLLOW", False) and getattr(C, "ROUTE_START_BLIND", False))
        self.park_w = PARK_W_MIN
        self._deferred: list | None = [] if self.blind else None
        self.along_mm = self._stall_along()
        self.lat_mm = 0.0
        # Sin sentido: rumbo/pose de relleno (solo HUD/logs). Nadie debe
        # llamar update() así; set_direction() los fija antes del primero.
        self.heading = _heading(self.section, self.direction) if self.direction else 0.0
        self.in_stall = True
        self._od: float | None = None
        self._tc = 0
        self._votes: dict[tuple[str, str], dict[str, int]] = {}
        self._vote_frame = 0
        self._row_moves: dict[tuple[str, str], tuple[str, str, int, int, int]] = {}
        self._row_obs: dict[tuple[str, str, str], list[float]] = {}
        # Igual pero solo lecturas cercanas (DIGITAL_MAP_ROW_MEDIAN_MAX_MM): la mediana que decide la fila.
        self._row_obs_near: dict[tuple[str, str, str], list[float]] = {}
        # (recta, color) -> [(along, lateral)] de cada detección: col_candidates (columna medio vista).
        self._col_obs: dict[tuple[str, str], list[tuple[float, float]]] = {}
        # Corrección a lo largo por la cinta naranja (DIGITAL_MAP_LINE_ALONG_FIX): vector (x, y) que se suma a
        # lo que ve la cámara, medido contra la cinta de verdad; vale solo en la recta donde se midió.
        self._line_fix: tuple[float, float] | None = None
        self._line_fix_tc = -9
        self._line_fix_hist: list[float] = []
        self.confirmed: dict[tuple[str, str], str] = {}
        self._best: dict[tuple[str, str], float] = {}
        self._x_conflict: dict[tuple[str, str], int] = {}
        self._card_conflict: dict[tuple[str, str, str], int] = {}
        # Color visible de la lata de 50/150 confirmada por recta: una X de ese color era ella misma.
        self._special: set[tuple[str, str]] = set()
        if self.direction:
            if self.blind:
                self.park_w = PARK_W_MIN if self.direction == "CW" else PARK_W_MAX
            self.pose_xy = self._stall_xy()
        else:
            # Centro del cajón (promedio de los dos arranques): dato del
            # campo, no un sentido supuesto. Solo para el HUD.
            a, b = stall_start_xy(self.parking, "CW"), stall_start_xy(self.parking, "CCW")
            self.pose_xy = (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]))
        self.line_world: list[tuple[float, float]] = []
        self._view_heading = self.heading
        self._aligned = False
        self._line_shifts: list[float] = []
        self._odom0: tuple[float, float] | None = None
        # Corrección acumulada por latas conocidas (mundo, mm).
        self._pose_fix = (0.0, 0.0)
        # Corrección de rumbo (grados, + horario) por la pendiente de la pared.
        self._yaw_fix = 0.0
        self._odom_last = (0.0, 0.0)
        self._dr_xy = (0.0, 0.0)
        self._dr_step = (0.0, 0.0)
        # Ventana de muestras (recorrido, lateral a estima, lateral por pared).
        self._wall_win: list[tuple[float, float, float]] = []
        self._wall_win_sec: str | None = None
        self._wall_rej: list[tuple[float, float]] = []
        self._dr_s = 0.0
        self._dr_lat = 0.0
        self._yaw_step = 0.0
        self._at_corner = False
        self._orange_y: float | None = None
        self._has_pass = False
        self._latched: dict[str, tuple[float, float]] = {}
        self._dF: float | None = None
        self._pp_turn_tc: int | None = None
        self._tpr = 12
        # Ruta del planificador (C.ROUTE_PLANNER): se recalcula solo cuando
        # cambia el conjunto de asientos confirmados.
        self._route = None
        self._route_key = None
        self._route_i = 0
        # Fallback si ruta conocida pero ROUTE_PLANNER apagado: no _build_line
        # cada frame (solo al cambiar sección/tc/confirmed).
        self._frozen_build: list[tuple[float, float]] = []
        self._frozen_build_key = None
        # Esquina open/closed/island (corner_planner), cache por confirmed.
        self._corner_plan = None
        self._corner_plan_key = None

    def set_direction(self, direction: str) -> bool:
        """Fija el sentido UNA vez, antes del primer update(). True si lo fijó.

        Si ya estaba fijado (config forzada o un dir= anterior) no lo cambia:
        el mapa ya ancló la pose y los votos con ese sentido.
        """
        if direction not in ("CW", "CCW"):
            raise ValueError(f"sentido inválido: {direction!r}")
        if self.direction is not None:
            if direction != self.direction:
                print(f"[DMAP] sentido {direction} ignorado: ya es {self.direction}", flush=True)
            return False
        self.direction = direction
        self.heading = _heading(self.section, direction)
        self._view_heading = self.heading
        if self.blind:
            self.park_w = PARK_W_MIN if direction == "CW" else PARK_W_MAX
        self.pose_xy = self._stall_xy()
        return True

    def _stall_along(self) -> float:
        # El cajón está fuera de la pared, del lado de atrás del w de la recta.
        # along negativo = todavía no entró al carril.
        return -200.0

    def _stall_xy(self) -> tuple[float, float]:
        # Misma cifra que el arranque en cajón (wro_field.stall_start_xy): no
        # lee la pose real. Es el EJE TRASERO (lo que integra el odómetro).
        return stall_start_xy(self.parking, self.direction, self.park_w)

    def replay_deferred(self, dx: float, dy: float) -> int:
        """Arranque ciego resuelto: vota lo guardado con la pose corrida (dx, dy)."""
        buf, self._deferred = self._deferred or [], None
        self._line_fix, self._line_fix_hist = None, []
        saved = (self.pose_xy, self._view_heading, self._orange_y, self.section, self._tc, self.in_stall)
        for feet, pose, vh, oy, sec, tc, stall in buf:
            self.pose_xy = (pose[0] + dx, pose[1] + dy)
            self._view_heading, self._orange_y, self.section, self._tc, self.in_stall = vh, oy, sec, tc, stall
            self._vote(feet)
        (self.pose_xy, self._view_heading, self._orange_y, self.section, self._tc, self.in_stall) = saved
        return len(buf)

    def section_of(self, turns: int) -> str:
        i = SECTIONS_CW.index(self.parking)
        step = 1 if self.direction == "CW" else -1
        return SECTIONS_CW[(i + step * turns) % 4]

    def update(self, ack: str | None, feet: list[tuple[float, float, str]],
               orange: dict | None = None) -> None:
        """feet: (bev_x, bev_y, color). orange: la cinta, para saber que la recta se acaba."""
        tc = _ack_num(ack, "tc")
        est = None
        if ack and "est=" in ack:
            est = ack.split("est=", 1)[1][:1]
        turns = int(tc) if tc is not None else self._tc
        if turns != self._tc:
            self._tc = turns
            self.section = self.section_of(turns)
            self.in_stall = False
            self.lat_mm = 0.0
        if est in ("S", "C", "R") and self.in_stall:
            self.in_stall = False
            self.section = self.section_of(turns)

        self._dF = _ack_num(ack, "dF")
        tpr = _ack_num(ack, "tpr")
        if tpr is not None:
            self._tpr = int(tpr)
        self._pose_from_ack(ack)
        if getattr(C, "DIGITAL_MAP_WALL_FIX", False) and not self.in_stall:
            h = math.radians(_heading(self.section, self.direction))
            wx, wy = self._dr_step
            self._dr_s += abs(wx * math.sin(h) + wy * math.cos(h))
            self._dr_lat += wx * math.cos(h) - wy * math.sin(h)
            if self._wall_win_sec != self.section:
                self._wall_win, self._wall_win_sec = [], self.section
                self._dr_lat = 0.0
            if est in ("S", "C", "R"):
                self._wall_fix(ack)
        self._note_orange(orange)
        self._note_line_fix(orange)
        if not self.in_stall:
            self.along_mm, self.lat_mm = self._section_frame(
                self.pose_xy[0], self.pose_xy[1], self.section)
        self._aligned = (not self.in_stall) and self._odom0 is not None

        lk = getattr(C, "DIGITAL_MAP_LOCK_TC", None)
        snap = dict(self.confirmed) if (lk is not None and self._tc >= int(lk) and self.confirmed) else None
        self._vote(feet)
        if snap is not None and self.confirmed != snap:
            # Vuelta 3: si llegó aquí el mapa ya estaba bien; ninguna señal se mueve, borra ni agrega (1119: N/T1 -> N/T3 en tc 9, choque).
            self.confirmed.clear()
            self.confirmed.update(snap)
        if not self.in_stall:
            self.along_mm, self.lat_mm = self._section_frame(
                self.pose_xy[0], self.pose_xy[1], self.section)
        # joint/qp: vuelta fija + ventana. _build_line: arco local (debe
        # rearmarse con la pose; cachearlo tras freeze deja la curva atrás).
        self.line_world = (self._planned_line() if getattr(C, "ROUTE_PLANNER", False)
                           else self._build_line())

    def _pose_from_ack(self, ack: str | None) -> None:
        """Uniciclo: px/py ya integran ds del odómetro con el yaw de la IMU.

        px crece hacia adelante del arranque y py a la izquierda. El arranque
        mira en el sentido de carrera de la recta del cajón (antes estaba fijo
        a cajón W / CW = norte, y en las otras semillas el mapa giraba mal).
        El rumbo del twin es el opuesto del yaw (CW).
        """
        px = _ack_num(ack, "px")
        py = _ack_num(ack, "py")
        yaw = _ack_num(ack, "yaw")
        if px is None or py is None or yaw is None:
            return
        if self._odom0 is None:
            self._odom0 = (px, py)
            self._odom_last = (px, py)
            self._dr_xy = self._stall_xy()
        h0 = _heading(self.parking, self.direction)
        r0 = math.radians(h0)
        fx, fy = math.sin(r0), math.cos(r0)       # adelante del arranque
        lx, ly = -math.cos(r0), math.sin(r0)      # izquierda del arranque
        dpx, dpy = px - self._odom_last[0], py - self._odom_last[1]
        self._odom_last = (px, py)
        # Incremental: cada tramo del odómetro se gira con la corrección de
        # rumbo vigente (_yaw_fix, 0 sin DIGITAL_MAP_WALL_FIX = igual que antes).
        wx, wy = fx * dpx + lx * dpy, fy * dpx + ly * dpy
        if self._yaw_fix:
            c, s_ = math.cos(math.radians(self._yaw_fix)), math.sin(math.radians(self._yaw_fix))
            wx, wy = wx * c + wy * s_, wy * c - wx * s_
        self._dr_xy = (self._dr_xy[0] + wx, self._dr_xy[1] + wy)
        self._dr_step = (wx, wy)
        self.pose_xy = (self._dr_xy[0] + self._pose_fix[0],
                        self._dr_xy[1] + self._pose_fix[1])
        new_h = (h0 - yaw + self._yaw_fix) % 360.0
        self._yaw_step = abs((new_h - self._view_heading + 180.0) % 360.0 - 180.0)
        self._view_heading = new_h
        self.heading = self._view_heading

    def _note_orange(self, orange: dict | None) -> None:
        self._orange_y = None
        self._at_corner = False
        if not orange or not orange.get("seen"):
            return
        # La naranja arrastrada a ciegas (dead reckoning) es la esquina que
        # ya quedó atrás: con ella toda lata de adelante "pasaba la cinta" y
        # votaba en la recta siguiente (3170839, E/X2 nunca se asentó).
        if orange.get("dead_reckoned"):
            return
        ny = orange.get("near_y")
        if ny is None:
            return
        fwd = (C.ROBOT_BEV_Y - float(ny)) * C.MM_PER_PX
        # Recién girado se sigue viendo la cinta de la esquina que quedó atrás:
        # tomada como la siguiente, la lata de adelante "pasaba la cinta" y se
        # buscaba en la recta siguiente (semilla 6: S/X1 ~45 vistas perdidas).
        behind = getattr(C, "DIGITAL_MAP_ORANGE_BEHIND_MM", None)
        if behind is not None and not self.in_stall and self.along_mm + _BEV_AHEAD_MM + fwd < float(behind):
            return
        self._orange_y = float(ny)
        # La cinta pegada al carro es el final de esta recta: toca girar.
        self._at_corner = fwd < 350.0

    def _note_line_fix(self, orange: dict | None) -> None:
        """La cinta naranja vista en el BEV contra la de verdad: cuánto va corrida la pose a lo largo de la
        recta. Las columnas de asientos están a 500 mm: con la pose ~300 mm corrida tras el giro (orillas50,
        el verde de E/X2 se votó en E/T2) una lata brinca de columna; la distancia lata-cinta en la imagen no
        depende de la pose. La cinta va diagonal (30/60° del carril): un error lateral entra x cot(ángulo)."""
        if not getattr(C, "DIGITAL_MAP_LINE_ALONG_FIX", False) or self.in_stall or self._odom0 is None:
            return
        # Arranque ciego sin resolver: la pose todavía no tiene el avance del cajón (gemelo: +141 en la
        # recta del cajón que luego sobraba al corregir el marco).
        if self._deferred is not None:
            return
        if not orange or not orange.get("seen") or orange.get("dead_reckoned"):
            return
        cv = orange.get("_curve")
        if not cv or self.direction is None:
            return
        mx, my = cv["mu"]
        ux, uy = cv["u"]
        a, b, c = cv["c"]
        t0, t1 = cv["t"]
        ts = np.linspace(t0, t1, 15)
        ss = a * ts * ts + b * ts + c
        bxs = mx + ts * ux - ss * uy
        bys = my + ts * uy + ss * ux
        px, py = self.pose_xy
        h = math.radians(self._view_heading)
        pts = []
        for bx, by in zip(bxs, bys):
            lat = (bx - C.ROBOT_BEV_X) * C.MM_PER_PX
            fwd = (C.ROBOT_BEV_Y - by) * C.MM_PER_PX + _BEV_AHEAD_MM
            if fwd < 150.0 or fwd > 900.0:
                continue
            pts.append((px + fwd * math.sin(h) + lat * math.cos(h), py + fwd * math.cos(h) - lat * math.sin(h)))
        if len(pts) < 5:
            return
        _x0, _y0, sn, cs = _lane_frame(self.section, self.direction)
        best = None
        for (qx, qy), (rx, ry) in orange_segments():
            vx, vy = rx - qx, ry - qy
            ln = math.hypot(vx, vy)
            ex, ey = vx / ln, vy / ln
            nx, ny = -ey, ex
            den = nx * sn + ny * cs
            if abs(den) < 0.3:
                continue
            # Distancia al SEGMENTO (no a la recta infinita: la de otra esquina pasaba cerca, gemelo
            # semilla 4 daba -357/+456 con la pose buena).
            seg = []
            for x, y in pts:
                t = min(max((x - qx) * ex + (y - qy) * ey, 0.0), ln)
                seg.append(math.hypot(x - (qx + t * ex), y - (qy + t * ey)))
            mean_abs = float(np.mean(seg))
            if best is None or mean_abs < best[0]:
                perp = [nx * (x - qx) + ny * (y - qy) for x, y in pts]
                best = (mean_abs, [-p_ / den for p_ in perp])
        if best is None or best[0] > float(getattr(C, "DIGITAL_MAP_LINE_FIX_MATCH_MM", 300.0)):
            return
        ds = np.asarray(best[1])
        d = float(np.median(ds))
        # Puntos de la cinta que no cuadran entre sí (curva mal ajustada, otra mancha naranja): fuera.
        if float(np.median(np.abs(ds - d))) > float(getattr(C, "DIGITAL_MAP_LINE_FIX_MAD_MM", 60.0)):
            return
        lim = float(getattr(C, "DIGITAL_MAP_LINE_FIX_MAX_MM", 300.0))
        if abs(d) > lim:
            return
        if self._tc != self._line_fix_tc:
            self._line_fix_hist = []
        self._line_fix_hist.append(d)
        del self._line_fix_hist[:-8]
        dm = float(np.median(self._line_fix_hist))
        if self._line_fix_tc != self._tc or self._line_fix is None or abs(dm - getattr(self, "_line_fix_last", 0.0)) > 30.0:
            print(f"[DMLINE] tc={self._tc} sec={self.section} along_fix={dm:+.0f} mm", flush=True)
            self._line_fix_last = dm
        self._line_fix = (dm * sn, dm * cs)
        self._line_fix_tc = self._tc

    def _along_of(self, x: float, y: float, section: str) -> float:
        x0, y0, sn, cs = _lane_frame(section, self.direction)
        dx, dy = x - x0, y - y0
        return dx * sn + dy * cs

    def _section_frame(self, x: float, y: float, section: str) -> tuple[float, float]:
        """(along desde la pared de atrás, derecha del sentido)."""
        x0, y0, sn, cs = _lane_frame(section, self.direction)
        dx, dy = x - x0, y - y0
        along = dx * sn + dy * cs
        right = dx * cs - dy * sn
        return along, right

    def _frozen(self) -> bool:
        ft = getattr(C, "DIGITAL_MAP_FREEZE_TC", None)
        return ft is not None and self._tc >= int(ft)

    def _vote(self, feet: list[tuple[float, float, str]]) -> None:
        # Twin con mapa ya conocido: no dejar que la visión mueva asientos
        # (replan thrashing + ruta distinta a la del Field).
        if getattr(C, "DIGITAL_MAP_SEED_CONFIRMED", False):
            return
        self._live = []
        self._vote_frame += 1
        if not feet:
            return
        if self._deferred is not None:
            self._deferred.append((list(feet), self.pose_xy, self._view_heading, self._orange_y,
                                   self.section, self._tc, self.in_stall))
            return
        px, py = self.pose_xy
        h = math.radians(self._view_heading)
        sections = [self.section]
        if not self.in_stall:
            sections.append(self.section_of(self._tc + 1))
        catalog: list[tuple[str, str, float, float]] = []
        for sec in sections:
            for sid, x, y in _seat_world(sec):
                along, right = self._section_frame(x, y, sec)
                catalog.append((sec, sid, along, right))
        protect_color = C.DIGITAL_MAP_RECHECK_COLOR
        rechecked = set()
        for bx, by, color in feet:
            if color not in ("Red", "Green"):
                continue
            lat = (bx - C.ROBOT_BEV_X) * C.MM_PER_PX
            fwd = (C.ROBOT_BEV_Y - by) * C.MM_PER_PX
            if fwd < 80.0 or fwd > 2200.0 or abs(lat) > 1400.0:
                continue
            # Hoja -> eje trasero, y del pie al centro de la lata (sobre el
            # rayo de la cámara). Sin esto la lata caía ~1 fila más cerca.
            fwd += _BEV_AHEAD_MM
            side = abs(lat) > fwd * _VOTE_TAN_MAX
            ray = math.hypot(fwd - _CAM_AHEAD_MM, lat)
            if ray > 1e-6:
                fwd += _FOOT_TO_CENTER_MM * (fwd - _CAM_AHEAD_MM) / ray
                lat += _FOOT_TO_CENTER_MM * lat / ray
            wx = px + fwd * math.sin(h) + lat * math.cos(h)
            wy = py + fwd * math.cos(h) - lat * math.sin(h)
            # Solo mientras el carro sigue en la recta donde se midió: tras el giro el localizador ya movió la
            # pose y el vector viejo cae en el lateral de la recta nueva (gemelo semilla 2: S/T3 -> S/T1, choque).
            if self._line_fix is not None and self._tc == self._line_fix_tc:
                wx, wy = wx + self._line_fix[0], wy + self._line_fix[1]
            # Delante de la naranja sigue esta recta. Pasada la cinta, es la siguiente.
            past = self._orange_y is not None and by < self._orange_y - 12.0
            ranked = []
            for sec, sid, sa, sr in catalog:
                if past and sec == self.section:
                    continue
                if self._orange_y is not None and not past and sec != self.section:
                    continue
                fa, fr = self._section_frame(wx, wy, sec)
                ranked.append((math.hypot(fa - sa, fr - sr), sec, sid, fr, sr, fa, sa))
            if not ranked:
                continue
            ranked.sort(key=lambda t: t[0])
            self._x_contradicted(ranked[0], color, side)
            self._card_contradicted(ranked[0], color, side, math.hypot(fwd, lat), wx, wy)
            near = [
                c for c in ranked
                if c[0] <= 320.0 and self._seat_ok(c[1], c[2], color, wx, wy)
            ]
            if not near:
                continue
            dist, sec, sid, fr, sr, fa, sa = near[0]
            if len(near) > 1 and near[1][0] - dist < 80.0:
                a, b = near[0], near[1]
                pick = a if abs(a[4] - a[3]) <= abs(b[4] - b[3]) else b
                dist, sec, sid, fr, sr, fa, sa = pick
            # Lata muy de lado con el carro todavía cruzado respecto a su recta (orillas50/52: el verde solo de
            # E/X visto a 25-35° saliendo de la esquina NE caía ~400 mm antes, en E/T2/T4; el rumbo va atrasado
            # en el giro): el voto cuenta pero no confirma ni da distancia. Tirarlo retrasaba N/T2 y S/T1.
            if side:
                ga0, _ = self._section_frame(wx, wy, sec)
                gx = self._section_frame(wx + 1.0, wy, sec)[0] - ga0
                gy = self._section_frame(wx, wy + 1.0, sec)[0] - ga0
                mis = abs((math.degrees(h - math.atan2(gx, gy)) + 180.0) % 360.0 - 180.0)
                weak = mis > _VOTE_MISALIGN_DEG
            else:
                weak = False
            # Lata de la recta siguiente vista de frente desde esta (orillas399-401: el rojo del inicio de N visto
            # desde E a ~800 mm con el carro aún recto caía 200 mm corto, en N/T1 en vez de N/T3): ahí la fila es
            # puro rango y el rango lejano es lo que peor mide la cámara real. Cuenta, pero confirma ya girando.
            nxt = getattr(C, "DIGITAL_MAP_NEXT_ROW_WEAK_DEG", None)
            if (not weak and nxt is not None and sec != self.section
                    and abs((self._view_heading - _heading(sec, self.direction) + 180.0) % 360.0 - 180.0) > float(nxt)):
                weak = True
            # orillas563: E/T4 visto desde N (26-31° de lado, rayo 300-600 mm) caía a 35-100 mm del asiento y
            # nunca confirmaba en la vuelta 1. Cerca y sin girar, con la calibración de cruces (11-29) sí mide.
            if (weak and sec != self.section and self._yaw_step <= 3.0
                    and ray <= float(getattr(C, "DIGITAL_MAP_WEAK_NEAR_MM", 0.0))):
                weak = False
            # Fila observada (coordenada lateral de la recta) antes de pegarla a un asiento:
            # route_mode la usa para saber qué filas de la columna son posibles (señal medio vista).
            obs = self._row_obs.setdefault((sec, _COL[sid], color), [])
            obs.append(fr)
            del obs[:-30]
            rmax = getattr(C, "DIGITAL_MAP_ROW_MEDIAN_MAX_MM", None)
            if rmax is not None and ray <= float(rmax):
                nobs = self._row_obs_near.setdefault((sec, _COL[sid], color), [])
                nobs.append(fr)
                del nobs[:-30]
            cobs = self._col_obs.setdefault((sec, color), [])
            cobs.append((fa, fr))
            del cobs[:-200]
            stuck = self._stick_seat(sec, sid, color, wx, wy, strong=not weak)
            if stuck != sid:
                sid = stuck
                sx, sy = self._seat_xy(sec, sid)
                dist = math.hypot(wx - sx, wy - sy)
                sa, sr = self._section_frame(sx, sy, sec)
                fr = sr
            if dist < 260.0 and abs(fr - sr) < 110.0:
                side = sr + 200.0 if color == "Red" else sr - 200.0
                side = max(-260.0, min(260.0, side))
                self._live.append((sec, sa, side))
            self._pull_known(wx, wy, color)
            key = (sec, sid)
            incumbent = self.confirmed.get(key)
            if protect_color and incumbent is not None and incumbent != color:
                # La cinta, las cartas y el pegado por color pueden ocultar
                # un asiento rival. Compara la geometría sin esos filtros.
                if (weak or key in rechecked or sec != self.section or self.in_stall
                        or abs(self._yaw_step) > 3.0 or dist > 100.0
                        or ray > 700.0 or abs(lat) > fwd * math.tan(math.radians(20.0))
                        or abs((self._view_heading - _heading(sec, self.direction) + 180.0)
                               % 360.0 - 180.0) > _VOTE_MISALIGN_DEG):
                    continue
                if any((sc, seat) != key
                       and math.hypot(wx - x, wy - y) < dist + 80.0
                       for sc in sections for seat, x, y in _seat_world(sc)):
                    continue
                rechecked.add(key)
            if not weak:
                self._best[key] = min(self._best.get(key, 9999.0), dist)
            bucket = self._votes.setdefault(key, {"Red": 0, "Green": 0})
            bucket[color] += 1
            other = "Red" if color == "Green" else "Green"
            if getattr(C, "DIGITAL_MAP_VOTE_LOG", False) and self.confirmed.get(key) != color:
                # Solo lo que todavía no está en el mapa: por qué una lata tarda en confirmarse (o cae en otro asiento).
                print(f"[DMVOTO] tc={self._tc} {sec}/{sid} {color[0]} {'debil' if weak else 'fuerte'} d={dist:.0f} "
                      f"mejor={self._best.get(key, 9999.0):.0f} n={bucket[color]}/{bucket[other]} fwd={fwd:.0f} lat={lat:.0f} "
                      f"w=({wx:.0f},{wy:.0f}) pose=({px:.0f},{py:.0f},{self._view_heading:.0f})", flush=True)
            if (not weak and bucket[color] >= int(getattr(C, "DIGITAL_MAP_CONFIRM_VOTES", 3))
                    and self._best[key] <= float(getattr(C, "DIGITAL_MAP_CONFIRM_DIST_MM", 160.0))
                    and bucket[color] >= bucket[other] + int(getattr(C, "DIGITAL_MAP_CONFIRM_LEAD", 2))
                    and self._seat_ok(sec, sid, color, wx, wy)):
                self._keep_closer_row(sec, sid, color, dist)
        for sec, sa, side in self._live:
            if side >= -40.0:
                continue
            prev = self._latched.get(sec)
            if prev is None:
                self._latched[sec] = (sa, side)
            elif side < prev[1]:
                self._latched[sec] = (prev[0], side)

    def row_candidates(self, sec: str, sid: str, color: str, tol_mm: float) -> list[str]:
        """Asientos de la columna de sid cuya fila queda a <= tol_mm de la mediana lateral observada
        para ese color (las dos si cayó entre filas). Sin observaciones, solo sid."""
        obs = self._row_obs.get((sec, _COL[sid], color))
        nmed = int(getattr(C, "DIGITAL_MAP_ROW_MEDIAN_N", 0) or 0)
        unsure = False
        if getattr(C, "DIGITAL_MAP_ROW_UNSURE_BOTH", False) and nmed > 0:
            # orillas987/988: E/T2 rojo confirmado como E/T4 desde > 1 m; la fila buena salió a 300-590 mm y lo rozó.
            # Sin nmed lecturas cercanas la fila no se sabe: las dos filas de la columna.
            near = self._row_obs_near.get((sec, _COL[sid], color)) or []
            unsure = len(near) < nmed
            obs = near or obs
        if not obs and not unsure:
            return [sid]
        m = float(np.median(obs)) if obs else 0.0
        out = []
        for other, ocol in _COL.items():
            if ocol != _COL[sid]:
                continue
            if other != sid and sec == self.parking and other in PARKING_FORBIDDEN_SEATS:
                continue   # reglamento: fila exterior vacía en la recta del cajón; el fantasma ahí más las maderas dejaba la ruta infactible (29/40 fallas)
            ox, oy = self._seat_xy(sec, other)
            if unsure or abs(self._section_frame(ox, oy, sec)[1] - m) <= tol_mm:
                out.append(other)
        return out or [sid]

    def stray_seats(self, known: dict, tol_mm: float, far_mm: float = 250.0,
                    min_n: int = 4) -> dict:
        """Detecciones que ninguna señal conocida explica -> asientos cerca de ellas.

        orillas110/111 (2026-11-20): el verde solo de E/X1 (fila interior, a la mitad) dejó dos
        grupos de votos: visto desde la recta N entrando a la esquina caía en along ~1190 (entre
        T2 y X1) y visto ya en E, ~2100 (T1). Ganó E/T1, la carta dejó X1 vacío y la ruta le pasó
        encima en la vuelta 2 (las dos corridas). El grupo que nadie explica se queda como
        "algo de este color está por aquí": todos los asientos de su fila a <= tol_mm.
        known: {(recta, asiento): color} (confirmados + provisionales). Devuelve {(recta, asiento): color}
        sin los que ya están en known."""
        out = {}
        for (sec, color), obs in self._col_obs.items():
            seats = [self._section_frame(*self._seat_xy(sec, s), sec)
                     for (sc, s), col in known.items() if sc == sec and col == color]
            stray = [(fa, fr) for fa, fr in obs
                     if all(math.hypot(fa - sa, fr - sr) > far_mm for sa, sr in seats)]
            if len(stray) < min_n:
                continue
            ma = float(np.median([a for a, _ in stray]))
            mr = float(np.median([r for _, r in stray]))
            for sid in _COL:
                if (sec, sid) in known:
                    continue
                if sec == self.parking and sid in PARKING_FORBIDDEN_SEATS:
                    continue
                sa, sr = self._section_frame(*self._seat_xy(sec, sid), sec)
                if abs(sr - mr) <= 150.0 and abs(sa - ma) <= tol_mm:
                    out[(sec, sid)] = color
        return out

    def correct_special_color(self, seat, visible, driving):
        """Correct the known sign's color without moving its row."""
        section, sid = seat
        for other, column in _COL.items():
            if column != _COL[sid]:
                continue
            key = (section, other)
            if self.confirmed.get(key) == visible:
                self.confirmed[key] = driving
                self._votes[key] = {"Red": 0, "Green": 0}
                print(f"[DMAP] {section}/{other} {visible} -> {driving} (altura confirmada)", flush=True)
            bucket = self._votes.get(key)
            if bucket is not None:
                bucket[visible] = 0
        # orillas585-588: el rojo de 150 en N/T3 visto de lejos quedó en N/X1 Rojo; la carta no deja X con
        # otra lata, así que esa X era la misma lata. Se suelta y la T queda con el color a manejar.
        if _COL[sid] != "M":
            self._special.add((section, visible))
        for x in ("X1", "X2"):
            if _COL[sid] != "M" and self.confirmed.get((section, x)) == visible:
                self.confirmed.pop((section, x))
                self._votes.pop((section, x), None)
                self._best.pop((section, x), None)
                print(f"[DMAP] {section}/{x} {visible} BORRADA: era la lata de altura en {section}/{sid}", flush=True)
        have = {s for (sc, s) in self.confirmed if sc == section}
        if not any(_COL[s] == _COL[sid] for s in have) and self._allows(section, have | {sid}):
            self.confirmed[seat] = driving
            print(f"[DMAP] {section}/{sid} {driving} (altura confirmada)", flush=True)

    def _keep_closer_row(self, sec: str, sid: str, color: str, distance: float) -> None:
        """T1 y T3 son la misma altura, solo cambia la fila. Se queda la más cercana."""
        col = _COL[sid]
        if self._frozen() and any((sec, o) in self.confirmed for o, c in _COL.items() if c == col and o != sid):
            return
        # orillas673: E/T3 visto 7 veces (mejor 184 mm) perdió contra 1 lectura de E/T1 a 94 mm tomada girando;
        # la vuelta 2 le pegó al verde. Con suficientes lecturas decide la mediana lateral, no la mejor sola.
        pick = None
        nmed = int(getattr(C, "DIGITAL_MAP_ROW_MEDIAN_N", 0) or 0)
        # orillas976: lejos (1.36 m) la fila es puro rango y medio grado de cabeceo la mueve ±200 mm (E/T2 -> E/T4).
        near_only = getattr(C, "DIGITAL_MAP_ROW_MEDIAN_MAX_MM", None) is not None
        obs = (self._row_obs_near if near_only else self._row_obs).get((sec, col, color)) or []
        if nmed > 0 and len(obs) >= nmed:
            m = float(np.median(obs))
            # orillas831: en la recta del cajón la fila de afuera (T3/X2/T4) no lleva latas; la mediana del verde
            # de W/T1 (pose ~150 mm corrida a la pared en la vuelta 3) eligió W/T3 25 veces.
            rows = {o: self._section_frame(*self._seat_xy(sec, o), sec)[1] for o, c in _COL.items()
                    if c == col and not (sec == self.parking and o in PARKING_FORBIDDEN_SEATS)}
            pick = min(rows, key=lambda o: abs(rows[o] - m))
            if pick != sid:
                print(f"[DMAP] {sec}/{sid} {color}: la fila mediana ({m:.0f}, n={len(obs)}) es {sec}/{pick}", flush=True)
                sid = pick
                if self._frozen() and any((sec, o) in self.confirmed for o, c in _COL.items() if c == col and o != sid):
                    return
        mine = self._best.get((sec, sid), 9999.0)
        for other, ocol in _COL.items():
            if other == sid or ocol != col:
                continue
            rival = (sec, other)
            theirs = self._best.get(rival, 9999.0)
            if pick is None and theirs + 80.0 < mine:
                return
            if pick is not None or mine + 80.0 < theirs:
                # Con la mediana de lecturas cercanas, la evidencia es la mediana, no la distancia de este voto al asiento viejo.
                d_move = 0.0 if (pick is not None and near_only) else distance
                if rival in self.confirmed and not self._confirm_row_move(rival, sid, color, d_move):
                    return
                if self.confirmed.pop(rival, None) is not None:
                    self._row_moves.pop(rival, None)
                    print(f"[DMAP] {sec}/{other} {color} BORRADA: {sec}/{sid} queda más cerca "
                          f"({mine:.0f} vs {theirs:.0f} mm)", flush=True)
            elif rival in self.confirmed:
                return
        key = (sec, sid)
        if self.confirmed.get(key) != color:
            self.confirmed[key] = color
            if C.DIGITAL_MAP_RECHECK_COLOR:
                # Una rectificación junta sus propios votos desde que quedó
                # resuelto el color anterior.
                other = "Red" if color == "Green" else "Green"
                self._votes.setdefault(key, {"Red": 0, "Green": 0})[other] = 0
            print(f"[DMAP] {sec}/{sid} {color}", flush=True)

    def _seat_xy(self, sec: str, sid: str) -> tuple[float, float]:
        return next((x, y) for name, x, y in _seat_world(sec) if name == sid)

    def _xy_of(self, sec: str, sid: str) -> tuple[float, float]:
        return self._seat_xy(sec, sid)

    def _confirm_row_move(self, old: tuple[str, str], sid: str, color: str, distance: float) -> bool:
        frames = C.DIGITAL_MAP_ROW_MOVE_FRAMES
        if frames <= 0:
            return True
        # orillas976: la lata de la recta siguiente (E/T4 -> E/T2, 30 lecturas) no se movía porque el carro aún contaba N.
        nxt = (getattr(C, "DIGITAL_MAP_ROW_MOVE_NEXT", False) and not self.in_stall
               and old[0] == self.section_of(self._tc + 1))
        if self._frozen() or (old[0] != self.section and not nxt) or distance > _SEAT_GATE_MM:
            return False
        candidate, observed, turns, last, count = self._row_moves.get(old, ("", "", -1, -1, 0))
        if (candidate, observed, turns) != (sid, color, self._tc) or self._vote_frame - last > 3:
            count, last = 0, -1
        if last != self._vote_frame:
            count += 1
            self._row_moves[old] = (sid, color, self._tc, self._vote_frame, count)
        return count >= frames

    def _stick_seat(self, sec: str, sid: str, color: str, wx: float, wy: float, *, strong: bool) -> str:
        """Mantiene el asiento confirmado hasta corroborar un cambio de fila."""
        sx, sy = self._seat_xy(sec, sid)
        d_new = math.hypot(wx - sx, wy - sy)
        if strong and d_new <= _SEAT_GATE_MM and self.confirmed.get((sec, sid)) == color:
            self._row_moves.pop((sec, sid), None)
        best_old: str | None = None
        best_d = 1e9
        for osid in _COL:
            if osid == sid:
                continue
            key = (sec, osid)
            if key not in self._votes and key not in self.confirmed:
                continue
            if self.confirmed.get(key) not in (None, color):
                continue
            ox, oy = self._seat_xy(sec, osid)
            d = math.hypot(wx - ox, wy - oy)
            if d < best_d:
                best_d, best_old = d, osid
        if best_old is None:
            return sid
        old, new = (sec, best_old), (sec, sid)
        frames = C.DIGITAL_MAP_ROW_MOVE_FRAMES
        if frames > 0 and old in self.confirmed and _COL[best_old] == _COL[sid]:
            if (not strong or d_new + _JUMP_MM >= best_d
                    or not self._confirm_row_move(old, sid, color, d_new)):
                return best_old
        elif best_d > d_new + 250.0:
            return sid
        if d_new + _JUMP_MM < best_d:
            self._move_seat(old, new, color)
            return sid
        return best_old

    def _move_seat(self, old: tuple[str, str], new: tuple[str, str], color: str) -> None:
        if old == new or new in self.confirmed:
            return
        if self._frozen() and old in self.confirmed:
            return
        self._row_moves.pop(old, None)
        was = self.confirmed.pop(old, None)
        previous_votes = self._votes.get(old, {}).get(color, 0)
        for store in (self._votes, self._best):
            if old in store and new not in store:
                store[new] = store.pop(old)
            else:
                store.pop(old, None)
        if was is not None:
            self.confirmed[new] = color
            if C.DIGITAL_MAP_RECHECK_COLOR:
                bucket = self._votes.setdefault(new, {"Red": 0, "Green": 0})
                bucket[color] = max(bucket[color], previous_votes)
                bucket["Red" if color == "Green" else "Green"] = 0
            print(f"[DMAP] {old[0]}/{old[1]} -> {new[0]}/{new[1]} {color}", flush=True)

    def _allows(self, sec: str, seats: set[str]) -> bool:
        """El conjunto cabe en alguna carta. En el cajón, solo la fila interior."""
        if not seats:
            return True
        if sec == self.parking and seats & set(PARKING_FORBIDDEN_SEATS):
            return False
        frozen = frozenset(seats)
        return any(frozen <= legal for legal in _CARD_SEAT_SETS)

    def _x2_taken(self, color: str, sec: str) -> bool:
        """Las cartas 9 y 10 son únicas: un solo X2 de cada color en el tapete."""
        for (s, sid), col in self.confirmed.items():
            if sid == "X2" and col == color and s != sec:
                return True
        return False

    def _x_contradicted(self, top, color: str, side: bool) -> None:
        """Una X confirmada no admite otra lata en la recta. Si se sigue viendo una lata de otro color
        de frente sobre un asiento T, la X estaba mal (orillas368: rojo de S/T3 visto de lejos cayó en
        S/X1, la carta tiraba el verde de S/T4 y lo chocó las 3 vueltas). Se suelta la X aunque esté congelada."""
        dist, sec, sid = top[0], top[1], top[2]
        if side or self.in_stall or sec != self.section or sid in ("X1", "X2") or dist > 160.0:
            return
        xs = [(sec, x) for x in ("X1", "X2") if self.confirmed.get((sec, x)) not in (None, color)]
        if not xs:
            return
        k = (sec, color)
        self._x_conflict[k] = self._x_conflict.get(k, 0) + 1
        if self._x_conflict[k] < int(getattr(C, "DIGITAL_MAP_X_CONFLICT_N", 5)):
            return
        self._x_conflict[k] = 0
        for key in xs:
            was = self.confirmed.pop(key)
            votes = self._votes.pop(key, None)
            self._best.pop(key, None)
            print(f"[DMAP] {key[0]}/{key[1]} {was} SOLTADA: {color} visto en {sec}/{sid} (la carta no deja X con otra lata)",
                  flush=True)
            # orillas441/537/545: la X era una T de la otra columna vista de lejos (el rango lejano sale corto).
            # Con una T en {sid}, la carta solo deja la lata en la columna opuesta: se recoloca en su fila
            # (X2 -> fila de T3/T4, X1 -> fila de T1/T2) en vez de perderla hasta la vuelta 2.
            if not getattr(C, "DIGITAL_MAP_X_RESEAT", False) or _COL[sid] == "M" or (sec, was) in self._special:
                continue
            col = "R" if _COL[sid] == "L" else "L"
            row = ("T4", "T3") if key[1] == "X2" else ("T2", "T1")
            new = next(s for s in row if _COL[s] == col)
            have = {s for (sc, s) in self.confirmed if sc == sec} | {sid}
            if (sec, new) in self.confirmed or not self._allows(sec, have | {new}):
                continue
            self.confirmed[(sec, new)] = was
            if votes is not None:
                self._votes[(sec, new)] = votes
            print(f"[DMAP] {key[0]}/{key[1]} -> {sec}/{new} {was} (recolocada: columna opuesta a {sid})", flush=True)

    def _card_contradicted(self, top, color: str, side: bool, ray: float, wx: float, wy: float) -> None:
        """Lata vista de cerca y de frente sobre un asiento que la carta no deja por otro asiento confirmado de la
        recta: tras DIGITAL_MAP_CARD_CONFLICT_N vistas se suelta el confirmado que estorba (aunque el mapa esté
        congelado), y el voto sigue normal. orillas833 (12-03, CW): el rojo de E/X1 visto a 1.5 m girando en la esquina
        NE se confirmó en E/T3 (el rango lejano girando sale +20-35 %); con E/T3 en el mapa la carta no deja X1 y
        _seat_ok tiraba en silencio todas las vistas cercanas: la ruta pasó a 147/106/79 mm de la lata y la tumbó en
        la vuelta 3. Es el caso general de _x_contradicted (X confirmada, lata en una T)."""
        n_req = int(getattr(C, "DIGITAL_MAP_CARD_CONFLICT_N", 0) or 0)
        dist, sec, sid = top[0], top[1], top[2]
        if (n_req <= 0 or side or self.in_stall or sec != self.section or dist > 160.0
                or abs(self._yaw_step) > 3.0
                or ray > float(getattr(C, "DIGITAL_MAP_CARD_CONFLICT_RAY_MM", 900.0))):
            return
        if (sec, sid) in self.confirmed or (sec == self.parking and sid in PARKING_FORBIDDEN_SEATS):
            return
        if sid in ("X1", "X2") and ((sec, color) in self._special or (sid == "X2" and self._x2_taken(color, sec))):
            return
        have = {s for (sc, s) in self.confirmed if sc == sec}
        if not have or self._allows(sec, have | {sid}):
            return
        # Los que estorban: quitar uno solo deja la carta posible, y está lejos de lo que se ve.
        block = [s for s in have
                 if self._allows(sec, (have - {s}) | {sid})
                 and math.hypot(wx - self._seat_xy(sec, s)[0], wy - self._seat_xy(sec, s)[1]) > 300.0]
        if not block:
            return
        k = (sec, sid, color)
        self._card_conflict[k] = self._card_conflict.get(k, 0) + 1
        if self._card_conflict[k] < n_req:
            return
        self._card_conflict[k] = 0
        for b in block:
            key = (sec, b)
            was = self.confirmed.pop(key, None)
            self._votes.pop(key, None)
            self._best.pop(key, None)
            self._row_moves.pop(key, None)
            print(f"[DMAP] {sec}/{b} {was} SOLTADA: {color} visto {n_req} veces de cerca en {sec}/{sid} "
                  f"(d={dist:.0f} rayo={ray:.0f}; la carta no deja los dos)", flush=True)

    def _seat_ok(self, sec: str, sid: str, color: str, wx: float, wy: float) -> bool:
        """Este asiento no rompe la carta de la recta."""
        if sec == self.parking and sid in PARKING_FORBIDDEN_SEATS:
            return False
        if sid == "X2" and self._x2_taken(color, sec):
            return False
        if sid in ("X1", "X2") and (sec, color) in self._special:
            return False
        have = {s for (sc, s) in self.confirmed if sc == sec}
        if sid in have:
            return True
        rivals = {s for s in have if _COL[s] == _COL[sid]}
        if not self._allows(sec, (have - rivals) | {sid}):
            return False
        if not rivals:
            return True
        sx, sy = self._seat_xy(sec, sid)
        rx, ry = self._seat_xy(sec, next(iter(rivals)))
        return math.hypot(wx - sx, wy - sy) + 50.0 < math.hypot(wx - rx, wy - ry)

    def _pull_known(self, wx: float, wy: float, color: str) -> None:
        """Corrige la pose con la lata confirmada de ese color más cercana.

        Antes solo con el asiento votado a < 100 mm: tras un giro el odómetro
        ya trae 70–110 mm de error (semillas 1, 2, 6), la lata caía en la otra
        fila y nunca corregía. Se busca entre las confirmadas de esta recta y
        solo si no hay otra del mismo color que pueda ser la vista.
        """
        if not getattr(C, "DIGITAL_MAP_SIGN_PULL", True):
            return
        sec = self.section
        # El ACK es del frame anterior: girando, la vista sale rotada unos
        # grados y la lata cae 5–10 cm al lado (corregía hacia el lado malo).
        if self.in_stall or self._yaw_step > 3.0:
            return
        cands = sorted(
            (math.hypot(wx - x, wy - y), sid)
            for (s, sid), col in self.confirmed.items() if s == sec and col == color
            for x, y in [self._seat_xy(s, sid)]
        )
        if not cands or cands[0][0] > _PULL_GATE_MM:
            return
        if len(cands) > 1 and cands[1][0] < cands[0][0] + 120.0:
            return
        self._pull_pose(wx, wy, sec, cands[0][1])

    def _pull_pose(self, wx: float, wy: float, sec: str, sid: str) -> None:
        """La lata conocida corrige el odómetro. Solo con el carro ya derecho."""
        if self._odom0 is None:
            return
        sec_h = _heading(sec, self.direction)
        err = (self._view_heading - sec_h + 180.0) % 360.0 - 180.0
        if abs(err) > 45.0:
            return
        sx, sy = next((x, y) for name, x, y in _seat_world(sec) if name == sid)
        ex, ey = (sx - wx) * 0.3, (sy - wy) * 0.3
        mag = math.hypot(ex, ey)
        if mag < 4.0:
            return
        if mag > 35.0:
            ex, ey = ex * 35.0 / mag, ey * 35.0 / mag
        self._pose_fix = (self._pose_fix[0] + ex, self._pose_fix[1] + ey)
        self.pose_xy = (self.pose_xy[0] + ex, self.pose_xy[1] + ey)

    def _occupied(self) -> list[tuple[str, float, float]]:
        """Asientos con lata (confirmada o con votos): (recta, x, y)."""
        keys = set(self.confirmed) | {k for k, v in self._votes.items() if v["Red"] or v["Green"]}
        return [(sec, *self._seat_xy(sec, sid)) for sec, sid in keys]

    def _yaw_from_wall(self, lw: float) -> None:
        """Rumbo por la pendiente: si a estima el lateral cambia distinto que
        contra la pared, el gyro trae un sesgo (escala ~1 %: ~10° en 3 vueltas)."""
        win = self._wall_win
        if win and self._dr_s - win[-1][0] > 250.0:
            win.clear()
        win.append((self._dr_s, self._dr_lat, lw))
        if win[-1][0] - win[0][0] < _YAW_WIN_MM:
            return
        n = len(win)
        ms = sum(w[0] for w in win) / n
        mr = sum(w[1] - w[2] for w in win) / n
        sxx = sum((w[0] - ms) ** 2 for w in win)
        if n < 6 or sxx < 1.0:
            win.clear()
            return
        b = sum((w[0] - ms) * (w[1] - w[2] - mr) for w in win) / sxx
        win.clear()
        step = math.degrees(math.atan(b)) * _YAW_GAIN
        step = max(-_YAW_STEP_DEG, min(_YAW_STEP_DEG, step))
        self._yaw_fix -= step

    def _wall_fix(self, ack: str | None) -> None:
        """Corrige la pose con los sonares contra las paredes conocidas.

        Lateral: el lateral del lado de afuera siempre ve la pared exterior;
        el de adentro solo frente a la isla. Longitudinal: el frontal contra la
        pared del fondo de la recta. Solo con el carro casi derecho, sin lata
        conocida entre el sonar y la pared, y si la lectura cae cerca de lo
        esperado (si no, lo que vio es una lata o la punta de la isla). Con
        encoder la deriva es de ~50–100 mm por giro y ninguna lata la corregía
        en las rectas sin latas confirmadas (semillas 13, 20: 350–430 mm).
        """
        if self._yaw_step > 3.0:
            return
        sec = self.section
        e = (self._view_heading - _heading(sec, self.direction) + 180.0) % 360.0 - 180.0
        if abs(e) > _WALL_FIX_MAX_DEG:
            return
        er = math.radians(e)
        ce, se = math.cos(er), math.sin(er)
        a, l = self._section_frame(self.pose_xy[0], self.pose_xy[1], sec)
        occ = []
        for osec, x, y in self._occupied():
            sa, sl = self._section_frame(x, y, sec)
            occ.append((sa, sl))
        outer_right = self.direction == "CCW"
        da = dl = 0.0
        # ── Lateral ──
        meas = []
        strong = False
        mr, mf = _US_SIDE_MOUNT
        # Los dos sonares suman el ancho del carril frente a la isla: es pared a
        # pared (una lata no da esa suma) y vale aunque la deriva pase la compuerta.
        dLw, dRw = _ack_num(ack, "dL"), _ack_num(ack, "dR")
        s_al0 = a + mf * ce
        if (dLw is not None and dRw is not None and 2.0 < dLw < 110.0 and 2.0 < dRw < 110.0
                and _ISLAND_A0 + 150.0 <= s_al0 <= _ISLAND_A1 - 150.0
                and abs(10.0 * (dLw + dRw) + 2.0 * mr * ce - _LANE_MM) < 40.0):
            l_both = 0.5 * ((-_LANE_MM / 2.0 + 10.0 * dLw + mr * ce)
                            + (_LANE_MM / 2.0 - 10.0 * dRw - mr * ce)) - mf * se
            if abs(l_both - l) < 2.0 * _LANE_MM / 5.0:
                meas.append(l_both)
                strong = abs(l_both - l) >= _WALL_GATE_MM
                self._wall_rej.clear()
        for key, side in (("dL", -1.0), ("dR", 1.0)):
            if meas:
                break
            d = _ack_num(ack, key)
            if d is None or d <= 2.0 or d >= 110.0:
                continue
            d *= 10.0
            s_lat = l + side * mr * ce + mf * se
            s_al = a + mf * ce - side * mr * se
            is_outer = (side > 0) == outer_right
            if not is_outer and not (_ISLAND_A0 + 150.0 <= s_al <= _ISLAND_A1 - 150.0):
                continue
            if not (300.0 <= s_al <= _SPAN_MM - 300.0):
                continue
            wall = side * _LANE_MM / 2.0
            if any(abs(sa - s_al) < 160.0 and min(s_lat, wall) - 30.0 < sl < max(s_lat, wall) + 30.0
                   for sa, sl in occ):
                continue
            # Maderas del cajón: el sonar exterior las ve 200 mm antes que la
            # pared y 6 frames iguales pasaban como deriva "fuerte" (semilla 2:
            # brinco de 121 mm en un frame -> el seguidor de ruta a la isla).
            if is_outer and sec == self.parking and self._near_barrier(s_al):
                continue
            # El cono toma la distancia perpendicular (|e| < medio cono).
            l_meas = wall - side * (d + mr * ce) - mf * se
            if abs(l_meas - l) < _WALL_GATE_MM:
                meas.append(l_meas)
                if is_outer:
                    self._wall_rej.clear()
            elif is_outer:
                # Fuera de la compuerta: si la pared exterior insiste con la misma
                # cifra varios frames seguidos, la deriva es real (no una lata).
                rej = self._wall_rej
                if rej and self._dr_s - rej[-1][0] > 150.0:
                    rej.clear()
                rej.append((self._dr_s, l_meas - l))
                n_rej = C.fr(6)
                if len(rej) >= n_rej:
                    inn = [r[1] for r in rej[-n_rej:]]
                    mu = sum(inn) / float(n_rej)
                    if max(inn) - min(inn) < 50.0 and abs(mu) < 450.0:
                        meas.append(l + mu)
                        strong = True
                        rej.clear()
        if meas:
            lw = sum(meas) / len(meas)
            dl = (lw - l) * (0.6 if strong else _WALL_GAIN)
            if getattr(C, "DIGITAL_MAP_WALL_YAW", True):
                self._yaw_from_wall(lw)
        # ── Longitudinal ──
        d = _ack_num(ack, "dF")
        if d is not None and 5.0 < d < 110.0 and abs(e) <= 8.0:
            d *= 10.0
            s_al = a + _FRONT_MOUNT_MM * ce
            s_lat = l + _FRONT_MOUNT_MM * se
            reach = _SPAN_MM - s_al
            cone = math.tan(math.radians(17.0))
            blocked = any(s_al < sa < _SPAN_MM and abs(sl - s_lat) < 60.0 + (sa - s_al) * cone
                          for sa, sl in occ)
            # La punta de la isla (along 2000) también cae en el cono.
            inner = 1.0 if not outer_right else -1.0
            if s_al < _ISLAND_A1:
                gap = _LANE_MM / 2.0 - inner * s_lat
                if gap < 40.0 + (_ISLAND_A1 - s_al) * cone:
                    blocked = True
            # La siguiente recta no tiene latas en este tramo; su fila exterior
            # sí puede caer en el cono si va pegado a la isla (ya en occ).
            if not blocked:
                a_meas = _SPAN_MM - d - _FRONT_MOUNT_MM * ce
                if abs(a_meas - a) < _WALL_GATE_MM and reach > 0.0:
                    da = (a_meas - a) * _WALL_GAIN
        if not da and not dl:
            return
        da = max(-_WALL_STEP_MM, min(_WALL_STEP_MM, da))
        if not strong:
            dl = max(-_WALL_STEP_MM, min(_WALL_STEP_MM, dl))
        else:
            # Aun la corrección "fuerte" va por pasos: un brinco de la pose de
            # más de un par de cm desestabiliza al seguidor de ruta.
            dl = max(-_WALL_STRONG_STEP_MM, min(_WALL_STRONG_STEP_MM, dl))
        h = math.radians(_heading(sec, self.direction))
        ex = da * math.sin(h) + dl * math.cos(h)
        ey = da * math.cos(h) - dl * math.sin(h)
        self._pose_fix = (self._pose_fix[0] + ex, self._pose_fix[1] + ey)
        self.pose_xy = (self.pose_xy[0] + ex, self.pose_xy[1] + ey)

    def _near_barrier(self, s_al: float, pad: float = 120.0) -> bool:
        """El sonar (along s_al de la recta del cajón) está a la altura de las maderas."""
        key = (self.parking, self.direction, self.park_w)
        if getattr(self, "_barrier_key", None) != key:
            alongs = [self._section_frame(x, y, self.parking)[0]
                      for box in _barrier_corners(self.parking, self.park_w) for x, y in box]
            self._barrier_span = (min(alongs), max(alongs))
            self._barrier_key = key
        a0, a1 = self._barrier_span
        return a0 - pad <= s_al <= a1 + pad

    def _next_section(self, sec: str) -> str:
        i = SECTIONS_CW.index(sec)
        step = 1 if self.direction == "CW" else -1
        return SECTIONS_CW[(i + step) % 4]

    def _cans_on(self, sec: str, along0: float, along1: float, latch: bool = True) -> list[tuple[float, float]]:
        """(altura, lado de paso) de las latas confirmadas en ese tramo."""
        out = []
        for (s, sid), color in self.confirmed.items():
            if s != sec:
                continue
            sx, sy = self._xy_of(sec, sid)
            sa, sr = self._section_frame(sx, sy, sec)
            if sa < along0 - 80.0 or sa > along1 + 40.0:
                continue
            side = sr + 200.0 if color == "Red" else sr - 200.0
            for osid, ox, oy in _seat_world(sec):
                if osid == sid or _COL.get(osid) != _COL.get(sid):
                    continue
                _, osr = self._section_frame(ox, oy, sec)
                if abs(osr - side) < 130.0:
                    side = osr + 90.0 if color == "Red" else osr - 90.0
            side = max(-320.0, min(320.0, side))
            # Cajón: no abrir tanto a la pared con el hueco magenta (SW en
            # 3170839: verde en S → esquina pegada → MANIOBRA en reversa).
            park_cap = float(getattr(C, "DIGITAL_MAP_PARK_OUTER_MAX_MM", 0.0) or 0.0)
            if park_cap > 0.0 and sec == self.parking and side < -park_cap:
                side = -park_cap
            out.append((sa, side))
        if latch:
            latched = self._latched.get(sec)
            if latched is not None and not any(abs(latched[0] - c[0]) < 250.0 for c in out):
                out.append(latched)
        taken = [c[0] for c in out]
        for lsec, sa, side in getattr(self, "_live", ()):
            if lsec != sec or sa < along0 - 80.0 or sa > along1 + 40.0:
                continue
            if any(abs(sa - csa) < 200.0 for csa in taken):
                continue
            out.append((sa, side))
        out.sort()
        return out

    def _put(self, pts, shifts, sec: str, along: float, shift: float) -> None:
        x, y, _ = _lane_pose(sec, self.direction, along, shift)
        x = max(-1320.0, min(1320.0, x))
        y = max(-1320.0, min(1320.0, y))
        if pts and abs(pts[-1][0] - x) < 20.0 and abs(pts[-1][1] - y) < 20.0:
            return
        pts.append((x, y))
        shifts.append(shift)

    def _ease(self, sec: str, along: float, cans=None) -> float:
        """Lado de paso de la lata que toca. Verde a la izquierda, rojo a la derecha.
        cans: _cans_on(sec, 0, 3200) ya calculado (el bucle de _build_line lo repite)."""
        if cans is None:
            cans = self._cans_on(sec, 0.0, 3200.0)
        if not cans:
            return 0.0

        def smooth(u: float) -> float:
            u = max(0.0, min(1.0, u))
            return u * u * (3.0 - 2.0 * u)

        def onto(sa: float, side: float) -> float:
            enter, done = sa - 1100.0, sa - 80.0
            if along <= enter:
                return 0.0
            if along >= done:
                return side
            return side * smooth((along - enter) / (done - enter))

        if along <= cans[0][0]:
            return onto(cans[0][0], cans[0][1])
        if along >= cans[-1][0]:
            side = cans[-1][1]
            # Verde: se queda a la izquierda el resto de la recta. Volver al
            # centro mete la línea en el siguiente verde, que todavía no se vio.
            if side < -40.0:
                return side
            back = cans[-1][0] + 120.0
            if along <= back:
                return side
            u = smooth((along - back) / 480.0)
            return side + (0.0 - side) * u
        prev = cans[0]
        nxt = cans[-1]
        for can in cans:
            if can[0] <= along:
                prev = can
            else:
                nxt = can
                break
        span = nxt[0] - prev[0]
        hold, arrive = prev[0] + span * 0.25, prev[0] + span * 0.7
        if span >= 600.0:
            # Cambio de lado (verde -> rojo) en 1 m: con 25–70 % el cruce era
            # de 45 cm para 60 cm de lado a lado (~53°) y el carro rozaba la
            # segunda lata (3170839, S/T4 -> S/T1). Se arranca apenas sale la
            # cola de la primera y se llega 15 cm antes de la segunda.
            hold, arrive = prev[0] + 120.0, nxt[0] - 150.0
        if along <= hold:
            return prev[1]
        if along >= arrive:
            return nxt[1]
        return prev[1] + (nxt[1] - prev[1]) * smooth((along - hold) / (arrive - hold))

    def _left_pass(self, sec: str) -> tuple[float, float] | None:
        """Primera lata de la recta si se pasa por la izquierda (verde)."""
        cans = self._cans_on(sec, 0.0, 3200.0, latch=False)
        if not cans or cans[0][1] >= -40.0:
            return None
        return cans[0]

    def _can_lat(self, sec: str, along: float) -> float | None:
        """Lateral del centro de la lata confirmada de esa recta más cercana a esa altura."""
        best = None
        for (s, sid), _color in self.confirmed.items():
            if s != sec:
                continue
            sa, sr = self._section_frame(*self._xy_of(sec, sid), sec)
            if best is None or abs(sa - along) < best[0]:
                best = (abs(sa - along), sr)
        return None if best is None or best[0] > 250.0 else best[1]

    def _green_ahead(self) -> tuple[float, float] | None:
        """(cuánto falta, lado) hasta el lado izquierdo del verde siguiente."""
        if not getattr(C, "DIGITAL_MAP_STEER", False) or self.in_stall or not self._aligned:
            return None
        nxt = self._next_section(self.section)
        lead = self._left_pass(nxt)
        if lead is None:
            return None
        corner = _lane_pose(self.section, self.direction, 2500.0, 0.0)
        na, _ = self._section_frame(corner[0], corner[1], nxt)
        hx, hy, _ = _lane_pose(nxt, self.direction, na, lead[1])
        against_wall = max(abs(hx), abs(hy)) > 1250.0
        hx = max(-1100.0, min(1100.0, hx))
        hy = max(-1100.0, min(1100.0, hy))
        dx, dy = hx - self.pose_xy[0], hy - self.pose_xy[1]
        h = math.radians(self.heading)
        fwd = dx * math.sin(h) + dy * math.cos(h)
        return fwd, against_wall

    def _route_known(self) -> bool:
        """Mapa congelado / semilla: la línea ya sabe cómo pasar las latas."""
        return bool(getattr(C, "DIGITAL_MAP_SEED_CONFIRMED", False))

    def _corner_planner_on(self) -> bool:
        return bool(getattr(C, "CORNER_PLANNER", False))

    def corner_plan(self):
        """CornerPlan de la esquina al final de la recta actual, o None."""
        if (not self._corner_planner_on() or self.direction is None
                or self.in_stall or not self.confirmed):
            return None
        key = (self.direction, self.section, tuple(sorted(self.confirmed.items())))
        if key != self._corner_plan_key:
            from . import corner_planner as cp
            self._corner_plan = cp.plan_corner_from_confirmed(
                self.direction, self.section, self.confirmed,
                parking=self.parking)
            self._corner_plan_key = key
            p = self._corner_plan
            sc = p.scored or {}
            lead = sc.get("lead") or {}
            print(
                f"[DMAP] corner {p.section}→{p.next_section} mode={p.mode} "
                f"hold={p.hold_dF_cm:.0f}cm along={p.release_along_mm:.0f} "
                f"apex={p.apex_lat_mm:.0f} entry={p.entry_lat_mm:.0f} "
                f"lead={lead.get('color', '-')}"
                f"@{lead.get('along', 0):.0f}/{lead.get('side', 0):.0f} "
                f"{p.solve_ms:.0f}ms",
                flush=True,
            )
        return self._corner_plan

    def corner_gf_cm(self) -> float | None:
        """gf= sugerido por el plan de esquina, o None."""
        p = self.corner_plan()
        return None if p is None else p.gf_cm

    def follow_line(self) -> bool:
        """Tras freeze: PP manda (prio=1) sin waits de verde/hold."""
        return (self._route_known()
                and bool(getattr(C, "DIGITAL_MAP_STEER", False))
                and not self.in_stall
                and self._aligned
                and self._tc < self._tpr
                and len(self.line_world) >= 4)

    def blocks_turn(self) -> bool:
        """Vuelta 1: prio=1 si hay verde en la boca (evita CRUCERO/reversa).

        Tras freeze → False; manda follow_line. Sin esto el ESP ignora el
        arco del PP y cae a MANIOBRA en reversa.
        """
        if self._route_known():
            return False
        if self._tc >= self._tpr:
            return False
        if self._pp_turn_tc == self._tc and not self.in_stall:
            return True
        if self._inner_lead(self._next_section(self.section)):
            return False
        plan = self.corner_plan()
        if plan is not None and not plan.opens_out:
            return False
        ahead = self._green_ahead()
        if ahead is None:
            return False
        block = ahead[0] > (480.0 if ahead[1] else 260.0)
        pp_cm = float(getattr(C, "DIGITAL_MAP_PP_TURN_CM", 0.0))
        if block and pp_cm > 0.0 and self._dF is not None and 0.0 < self._dF <= pp_cm:
            self._pp_turn_tc = self._tc
            print(f"[DMAP] esquina por PP tc={self._tc} dF={self._dF:.0f}", flush=True)
        return block

    def _inner_lead(self, sec: str) -> bool:
        """La primera lata de la recta se pasa por el lado de adentro."""
        cans = self._cans_on(sec, 0.0, 3200.0, latch=False)
        if not cans or cans[0][0] > 1300.0:
            return False
        side = cans[0][1]
        # CW gira a la derecha: adentro = derecha (+). CCW al revés.
        return side > 40.0 if self.direction == "CW" else side < -40.0

    def holds_for_center(self) -> bool:
        """Vuelta 1: retrasar GR hasta dF<=hold. Tras freeze → no."""
        if self._route_known():
            return False
        if not getattr(C, "DIGITAL_MAP_STEER", False) or self._tc >= self._tpr:
            return False
        if self.in_stall or not self._aligned:
            return False
        if self.along_mm < 1500.0:
            return False
        err = (self.heading - _heading(self.section, self.direction) + 180.0) % 360.0 - 180.0
        if abs(err) > 30.0:
            return False
        if self._inner_lead(self._next_section(self.section)):
            return False
        plan = self.corner_plan()
        if plan is not None:
            if not plan.opens_out:
                return False
            dF_ok = self._dF is not None and 0.0 < self._dF <= plan.hold_dF_cm
            along_ok = self.along_mm >= plan.release_along_mm
            return not (dF_ok or along_ok)
        hold = self._hold_cm()
        if hold <= 0.0 or self._dF is None or self._dF <= 0.0:
            return False
        return self._dF > hold

    def _hold_cm(self) -> float:
        plan = self.corner_plan()
        if plan is not None:
            return float(plan.hold_dF_cm)
        if self._inner_lead(self._next_section(self.section)):
            hold = float(getattr(C, "DIGITAL_MAP_TURN_HOLD_INNER_CM", 0.0))
        else:
            hold = float(getattr(C, "DIGITAL_MAP_TURN_HOLD_CM", 0.0))
        # Salida de la recta del cajón: girar antes para no comerse la esquina.
        if self.section == self.parking:
            park = float(getattr(C, "DIGITAL_MAP_TURN_HOLD_PARK_CM", 0.0) or 0.0)
            if park > 0.0:
                hold = park if hold <= 0.0 else min(hold, park)
        return hold

    def _hold_along(self) -> float | None:
        """Altura de la recta donde se suelta el giro (para que la línea no doble antes)."""
        plan = self.corner_plan()
        if plan is not None:
            return float(plan.release_along_mm)
        hold = self._hold_cm()
        if hold <= 0.0:
            return None
        return _SPAN_MM - _FRONT_MOUNT_MM - hold * 10.0

    def needs_line(self) -> bool:
        """El carro va del lado malo de la lata. El gyro lo deja irse derecho."""
        if not getattr(C, "DIGITAL_MAP_STEER", False) or self.in_stall or not self._aligned:
            return False
        target = self._ease(self.section, self.along_mm + 180.0)
        if target < -40.0:
            return self.lat_mm > target + 70.0
        # Rojo igual (3: sale del giro encima de la fila del rojo y el gyro
        # sigue derecho hasta pegarle).
        if target > 40.0:
            return self.lat_mm < target - 70.0
        return False

    def hold_pasado(self) -> bool:
        """No enderezar: RECUPERANDO se iría derecho y el giro cortaría el verde."""
        # Tampoco si todavía no llega al lado de paso de la lata que viene:
        # RECUPERANDO lo endereza a medio camino y se la lleva (semilla 3).
        if self.needs_line():
            return True
        ahead = self._green_ahead()
        if ahead is None:
            return False
        nxt = self._next_section(self.section)
        along, lat = self._section_frame(self.pose_xy[0], self.pose_xy[1], nxt)
        lead = self._left_pass(nxt)
        if lead is None:
            return False
        on_left = lat <= lead[1] + 80.0
        past = along >= lead[0] - 40.0
        return not (on_left and past)

    def _build_line(self) -> list[tuple[float, float]]:
        """Entra al lado de paso y a la esquina con una curva, no con un escalón."""
        if self.in_stall:
            self._line_shifts = []
            self._has_pass = False
            self._steer_ok = False
            return []
        join = 2500.0
        sec = self.section
        along = self.along_mm
        if along > join + 40.0:
            sec = self._next_section(sec)
            along, _ = self._section_frame(self.pose_xy[0], self.pose_xy[1], sec)
        along = min(max(along, 0.0), join - 40.0)
        step = 50.0
        pts: list[tuple[float, float]] = []
        shifts: list[float] = []
        _, car_lat = self._section_frame(self.pose_xy[0], self.pose_xy[1], sec)
        corner = _lane_pose(sec, self.direction, join, 0.0)
        nxt = self._next_section(sec)
        na, _ = self._section_frame(corner[0], corner[1], nxt)
        # Ya pasada la zona de esta recta: si la siguiente abre con verde,
        # no se vuelve al centro (eso deja la línea del lado contrario).
        # Se aguanta el lado de esta recta y la curva sube a la izquierda
        # del verde antes de doblar.
        lead = self._left_pass(nxt)
        mine = self._cans_on(sec, 0.0, 3200.0)
        # CornerPlan solo manda hold/gf (vueltas 2–3). Geometría = _ease +
        # knee del verde. Con mapa conocido, si ESTA recta termina en rojo no
        # abrir el arco al verde siguiente (vuelta abierta en rojo).
        plan = self.corner_plan() if sec == self.section else None
        if plan is not None:
            last_col = (plan.scored or {}).get("last") or {}
            if last_col.get("color") == "Red" or (mine and mine[-1][1] > 40.0):
                lead = None
        end = join - 420.0
        # Vuelta 1 sin lead verde: no doblar tan pronto (corta isla). Tras
        # freeze (_route_known) la curva va sin alargar — no es el wait de
        # sonar/prio; solo geometría.
        hold_at = None
        if (not self._route_known() and lead is None and sec == self.section
                and not self._inner_lead(nxt)):
            hold_at = self._hold_along()
        if hold_at is not None:
            end = max(end, hold_at + 100.0)
        knee = None
        # Lateral de la recta después de la última lata (con lead verde). Antes
        # era car_lat siempre: con la lata todavía adelante la línea iba hacia
        # su lado de paso y, al llegar a la altura de la lata, regresaba de
        # golpe al lateral del carro, encima de ella (3170839 W/X2 rojo).
        hold_lat = car_lat
        if lead is not None and mine and along < mine[-1][0]:
            hold_lat = mine[-1][1]
        if lead is not None:
            # La esquina la dobla el PP (prio=1). Vértice = cruce del lado del
            # carro en esta recta con el lado de paso del verde en la otra;
            # se redondea con _KNEE_MM. Antes el arco salía del centro del
            # carril: con el carro del lado de adentro la curva terminaba
            # detrás de él y el PP seguía derecho a la pared.
            sh2 = max(-320.0, min(320.0, lead[1]))
            # 2ª+ vuelta: el knee al verde iba demasiado a la pared exterior.
            outer_cap = float(getattr(C, "DIGITAL_MAP_KNOWN_OUTER_CAP_MM", 140.0))
            if self._route_known() and outer_cap > 0.0:
                if self.direction == "CW":
                    sh2 = max(sh2, -outer_cap)
                else:
                    sh2 = min(sh2, outer_cap)
            # El tope no puede meter la línea al verde: con el verde pegado a
            # la pared (T4, centro a -100) el tope de 140 dejaba el centro del
            # carro a 40 mm del de la lata (3170839 E/T4: 14 mm de holgura).
            can_lat = self._can_lat(nxt, lead[0])
            if can_lat is not None:
                sh2 = min(sh2, can_lat - _CLEAR_MM)
            ka = _lane_pose(sec, self.direction, 0.0, hold_lat)
            kb = _lane_pose(nxt, self.direction, 0.0, sh2)
            hs = math.radians(_heading(sec, self.direction))
            fsx, fsy = math.sin(hs), math.cos(hs)
            t_k = (kb[0] - ka[0]) * fsx + (kb[1] - ka[1]) * fsy
            knee = (ka[0] + fsx * t_k, ka[1] + fsy * t_k)
            end = t_k - _KNEE_MM
        a = along
        last_lat = car_lat
        while a < end:
            target = self._ease(sec, a, mine)
            if lead is not None and (not mine or a >= mine[-1][0]):
                # No regresar al rojo: la línea de adelante se queda del lado
                # de paso (o del carro, si ya pasó) para subir a la izquierda
                # del verde por el knee, que va sobre este mismo lateral.
                target = hold_lat
            u = min(1.0, max(0.0, (a - along) / 280.0))
            u = u * u * (3.0 - 2.0 * u)
            last_lat = car_lat + (target - car_lat) * u
            self._put(pts, shifts, sec, a, last_lat)
            a += step
        # La curva sale del último lateral que usó la recta (antes: el de
        # _ease o car_lat, distinto si la recta era corta -> escalón).
        sh0 = hold_lat if lead is not None else self._ease(sec, max(a - 40.0, along), mine)
        p0 = _lane_pose(sec, self.direction, max(a - 40.0, along), sh0)
        hrad = math.radians(_heading(sec, self.direction))
        fx, fy = math.sin(hrad), math.cos(hrad)
        nxt_cans = self._cans_on(nxt, 0.0, 3200.0)
        if lead is not None and knee is not None:
            bow = knee
            kn_a, _ = self._section_frame(knee[0], knee[1], nxt)
            p2 = _lane_pose(nxt, self.direction, kn_a + _KNEE_MM, sh2)
            p2 = (p2[0], p2[1])
        else:
            sh2 = self._ease(nxt, na + 700.0, nxt_cans)
            p2 = _lane_pose(nxt, self.direction, na + 700.0, sh2)
            # Vértice = cruce de esta recta (desde p0, hacia adelante) con la
            # siguiente (por p2). Antes se corría p0 hacia la DERECHA: la curva
            # salía perpendicular al carro y llegaba con el rumbo de la recta
            # vieja (quiebres de ~90° en ambas puntas; y en CCW, cuerda recta).
            rx, ry = math.cos(hrad), -math.sin(hrad)
            right_amt = max(0.0, (p2[0] - p0[0]) * rx + (p2[1] - p0[1]) * ry)
            bow = (p0[0] + rx * right_amt, p0[1] + ry * right_amt)
        for i in range(1, 13):
            t = i / 12.0
            u = 1.0 - t
            x = u * u * p0[0] + 2 * u * t * bow[0] + t * t * p2[0]
            y = u * u * p0[1] + 2 * u * t * bow[1] + t * t * p2[1]
            if pts and abs(pts[-1][0] - x) < 12 and abs(pts[-1][1] - y) < 12:
                continue
            x = max(-1320.0, min(1320.0, x))
            y = max(-1320.0, min(1320.0, y))
            pts.append((x, y))
            shifts.append(max(abs(sh0), abs(sh2)) * math.sin(t * math.pi))
        b = na + 700.0
        if lead is not None and knee is not None:
            b = self._section_frame(p2[0], p2[1], nxt)[0] + step
        tail0 = b
        while b < na + 1100.0:
            if lead is not None and b < lead[0] + 220.0:
                # Mismo lateral que el knee (sh2): antes lead[1] sin el tope,
                # 160 mm de escalón justo en el verde.
                sh = sh2 if knee is not None else lead[1]
            else:
                sh = self._ease(nxt, b, nxt_cans)
                if lead is not None and knee is not None:
                    u = min(1.0, max(0.0, (b - max(tail0, lead[0] + 220.0)) / 300.0))
                    sh = sh2 + (sh - sh2) * u * u * (3.0 - 2.0 * u)
            self._put(pts, shifts, nxt, b, sh)
            b += step
        self._line_shifts = shifts
        self._has_pass = any(abs(s) > 12.0 for s in shifts)
        nxt = self._next_section(sec)
        self._steer_ok = any(s == sec or s == nxt for (s, _sid) in self.confirmed)
        return pts

    def _planned_line(self) -> list[tuple[float, float]]:
        """Ruta de route_planner: UNA vez por conjunto de asientos confirmados.

        Devuelve los puntos de la ruta por delante del carro (~1500 mm). Misma
        interfaz que _build_line: deja _line_shifts, _has_pass y _steer_ok."""
        if self.in_stall or self.direction is None:
            self._line_shifts = []
            self._has_pass = False
            self._steer_ok = False
            return []
        from . import route_planner as rp
        backend = str(getattr(C, "RACING_LINE", "qp") or "qp").lower()
        key = (self.direction, backend, tuple(sorted(self.confirmed.items())))
        if key != self._route_key:
            if backend == "joint":
                from . import racing_line_astar as rla
                pil = rp.pillars_from_seats(self.confirmed)
                start = self.section or self.parking or "N"
                lap = rla.plan_lap_joint(self.direction, pil, start_section=start)
                self._route = rp.Route(
                    x=lap.x, y=lap.y, heading_deg=lap.heading_deg,
                    kappa=lap.kappa, s=lap.s, direction=lap.direction,
                    length_mm=lap.length_mm, solve_ms=lap.solve_ms,
                    kappa_ok=lap.kappa_ok,
                )
            else:
                self._route = rp.plan_lap(self.direction, self.confirmed)
            self._route_key = key
            self._route_i = -1
        r = self._route
        n = len(r.x)
        px, py = self.pose_xy
        d2 = (r.x - px) ** 2 + (r.y - py) ** 2
        if self._route_i < 0:
            # Primera vez: la estación más cercana que mira para donde mira el carro.
            err = np.abs((r.heading_deg - self.heading + 180.0) % 360.0 - 180.0)
            i = int(np.argmin(d2 + np.where(err > 90.0, 1e8, 0.0)))
        else:
            # Después: ventana hacia adelante, sin saltos hacia atrás.
            win = (self._route_i + np.arange(-2, 16)) % n
            i = int(win[np.argmin(d2[win])])
        self._route_i = i
        m = int(1500.0 / max(r.length_mm / n, 1.0))
        idx = (i + np.arange(m)) % n
        pts = [(float(r.x[j]), float(r.y[j])) for j in idx]
        sec = self.section
        shifts = [self._section_frame(x, y, sec)[1] for x, y in pts]
        self._line_shifts = shifts
        self._has_pass = any(abs(s) > 12.0 for s in shifts)
        nxt = self._next_section(sec)
        self._steer_ok = any(s == sec or s == nxt for (s, _sid) in self.confirmed)
        return pts

    def _target_lat(self) -> float:
        """Lado de paso del asiento confirmado más cercano por delante."""
        best = None
        h = math.radians(self.heading)
        fx, fy = math.sin(h), math.cos(h)
        rx, ry = math.cos(h), -math.sin(h)
        px, py = self.pose_xy
        for (sec, sid), color in self.confirmed.items():
            if sec != self.section:
                continue
            sx, sy = self._xy_of(sec, sid)
            dx, dy = sx - px, sy - py
            fwd = dx * fx + dy * fy
            if fwd < 0.0:
                continue
            lat = dx * rx + dy * ry
            if best is None or fwd < best[0]:
                best = (fwd, lat, color)
        if best is None:
            return 0.0
        _, lat, color = best
        shift = lat + _CLEAR_MM if color == "Red" else lat - _CLEAR_MM
        return float(max(-_LAT_CAP_MM, min(_LAT_CAP_MM, shift)))

    def line_bev(self) -> list[tuple[int, int]]:
        """La línea del mapa, en la hoja de 400 px. Vacía si no hay nada que seguir."""
        if not self._aligned or not self._steer_ok or len(self.line_world) < 4:
            return []
        px, py = self.pose_xy
        h = math.radians(self.heading)
        out = []
        for wx, wy in self.line_world:
            dx, dy = wx - px, wy - py
            # La hoja nace en el eje delantero.
            fwd = dx * math.sin(h) + dy * math.cos(h) - _BEV_AHEAD_MM
            right = dx * math.cos(h) - dy * math.sin(h)
            bx = int(round(C.ROBOT_BEV_X + right / C.MM_PER_PX))
            by = int(round(C.ROBOT_BEV_Y - fwd / C.MM_PER_PX))
            if fwd < -80.0 or fwd > 900.0:
                continue
            if -160 <= bx < C.BEV_W + 160 and -40 <= by <= C.ROBOT_BEV_Y + 20:
                out.append((max(0, min(C.BEV_W - 1, bx)), max(0, min(C.ROBOT_BEV_Y - 1, by))))
        return out

    def render(self, size: int = 520, *, route_line=None, route_closed=False,
               route_label=None, empty=None, view_pose=None) -> np.ndarray:
        """Marca los asientos vacíos y pinta el carro en view_pose (x, y, rumbo en grados) si se indica."""
        empty = empty or set()
        img = np.full((size, size, 3), (232, 224, 208), np.uint8)
        scale = (size - 24) / _SPAN_MM

        def px(x: float, y: float) -> tuple[int, int]:
            return (int(round(size / 2 + x * scale)), int(round(size / 2 - y * scale)))

        def poly(pts, color, thick=1):
            p = np.array([px(a, b) for a, b in pts], np.int32)
            cv2.polylines(img, [p], True, color, thick, cv2.LINE_AA)

        half_o, half_i = OUTER_HALF_MM, INNER_HALF_MM
        outer = [(half_o, -half_o), (half_o, half_o), (-half_o, half_o), (-half_o, -half_o)]
        inner = [(half_i, -half_i), (half_i, half_i), (-half_i, half_i), (-half_i, -half_i)]
        poly(outer, (40, 40, 40), 2)
        poly(inner, (40, 40, 40), 2)
        for box in _barrier_corners(self.parking, self.park_w):
            poly(box, (180, 0, 180), 2)

        for sec in SECTIONS_CW:
            for sid, x, y in _seat_world(sec):
                col = self.confirmed.get((sec, sid))
                votes = self._votes.get((sec, sid))
                if col is None and votes:
                    col = "Red" if votes["Red"] > votes["Green"] else "Green"
                    if max(votes.values()) <= 0:
                        col = None
                if col == "Red":
                    solid = (sec, sid) in self.confirmed
                    cv2.circle(img, px(x, y), 5, (0, 0, 220), -1 if solid else 1, cv2.LINE_AA)
                elif col == "Green":
                    solid = (sec, sid) in self.confirmed
                    cv2.circle(img, px(x, y), 5, (0, 170, 0), -1 if solid else 1, cv2.LINE_AA)
                elif (sec, sid) in empty:
                    cv2.drawMarker(img, px(x, y), (120, 120, 120), cv2.MARKER_TILTED_CROSS, 8, 1, cv2.LINE_AA)
                else:
                    cv2.circle(img, px(x, y), 4, (150, 150, 150), 1, cv2.LINE_AA)

        # El runtime puede entregar la DP completa. line_world es solo la
        # guía local auxiliar, y no representa la ruta de RouteMode.
        shown_line = self.line_world if route_line is None else route_line
        if len(shown_line) >= 2:
            lp = np.array([px(x, y) for x, y in shown_line], np.int32)
            cv2.polylines(img, [lp], route_closed, (40, 90, 220), 2, cv2.LINE_AA)
        if route_label:
            cv2.putText(img, route_label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                        .45, (40, 40, 40), 1, cv2.LINE_AA)

        cx, cy, heading = (*self.pose_xy, self.heading) if view_pose is None else view_pose
        rad = math.radians(heading)
        tip = px(cx + 80 * math.sin(rad), cy + 80 * math.cos(rad))
        # Chasis a escala: pose_xy es el eje trasero.
        fx, fy = math.sin(rad), math.cos(rad)
        rx, ry = fy, -fx
        hw = C.ROBOT_WIDTH_MM / 2.0
        body = [(cx + a * fx + b * rx, cy + a * fy + b * ry)
                for a, b in ((-C.REAR_OVERHANG_MM, -hw), (-C.REAR_OVERHANG_MM, hw),
                             (C.ROBOT_LENGTH_MM - C.REAR_OVERHANG_MM, hw),
                             (C.ROBOT_LENGTH_MM - C.REAR_OVERHANG_MM, -hw))]
        poly(body, (30, 30, 30), 1)
        cv2.circle(img, px(cx, cy), 3, (30, 30, 30), -1, cv2.LINE_AA)
        cv2.arrowedLine(img, px(cx, cy), tip, (30, 30, 30), 1, tipLength=0.4)
        cv2.putText(
            img, f"{self.section}  {self.along_mm:.0f}mm",
            (8, size - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 40, 40), 1, cv2.LINE_AA,
        )
        if not self.confirmed:
            cv2.putText(img, "sin latas", (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (80, 80, 80), 1, cv2.LINE_AA)
        return img
