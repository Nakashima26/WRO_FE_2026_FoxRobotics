"""Modo ruta del lado de la Pi: mapa -> ruta en mm -> el ESP la sigue.

Reparto:
* Pi: visión + mapa de señales (DigitalMap), qué asientos ya se conocen,
  planeación de la ruta (ring_route), localización (localizer) y la velocidad
  permitida según lo que falta por ver.
* ESP: pure pursuit sobre la ruta con su odometría, a la velocidad del loop
  (RTB/RTP/RTE + rt=1,rtx,rty,rth,rv en el V2).

Vuelta 1 (mapa incompleto): un asiento sin resolver es un obstáculo sin lado
de paso (la ruta no pasa por donde podría haber una señal). Un asiento se
resuelve si el mapa lo confirma, si las reglas de las cartas lo descartan, o
si estuvo a buena vista de la cámara suficientes frames sin aparecer nada. Si
el siguiente asiento sin resolver queda cerca sobre la ruta, el carro frena
hasta resolverlo. Cada vez que cambia lo conocido se replanea anclado a la
pose del carro.

Arranque ciego (ROUTE_START_BLIND, start_fix.py): el cajón puede estar en
cualquier punto de la recta de salida. Hasta saber el avance del carro todo va
en el marco "supuesto" (cajón lo más atrás posible); la cámara se guarda sin
votar y la recta del cajón se planea con lo que la cámara ve relativo al carro
(una sola señal posible adelante, en la fila interior). Al fijar el avance se
corre la pose, se vota lo guardado y se replanea; el ESP sigue con la
transformación del marco viejo hasta tener la ruta nueva completa.
"""

from __future__ import annotations

from copy import copy
import math
import os
import time

import cv2
import numpy as np

from . import config as C
from . import ring_route as RR
from .digital_map import feet_world
from .motor_curve import forward_curve
from .localizer import Localizer, _ack_num
from .start_fix import StartFix
from .park_refine import ParkRefine, ParkRefineCorroborated
from .park_vision import ParkLandmark, ParkVision
from .wro_field import (INNER_HALF_MM, OUTER_HALF_MM, PARK_W_MAX, PARK_W_MIN, PARKING_FORBIDDEN_SEATS, SEATS,
                        SECTIONS_CW, SIGN_MM, blue_segments, orange_segments, section_to_world, world_to_section)

_ROW_H = SEATS["T1"][0]          # fila interior (600 mm de la pared exterior)
_ROW_BAND_MM = 160.0             # detección que cae en la fila interior
_CLUSTER_GAP_MM = 150.0
_FENCE_STEP_MM = 100.0

def cte_urgent_holds(cte_mm: float, dh_deg: float, wall_mm: float, sign_mm: float, island_mm: float) -> bool:
    """Sigue el tope de 110 salvo en la cuerda larga.

    Ahí el carro va a más de 100 mm de la ruta y la ruta, a 500 mm, ya dobla
    (n3 s21 / n2 s24 / n3 s24: |cte| > 120 mm y más de 30°). n3 s16 es el
    mismo desvío sobre una recta (0–5°) y n1 s8 solo llega a 49 mm: soltar
    el tope ahí alarga la vuelta. Con la huella a menos de 40 mm de pared,
    lata confirmada o isla, el tope se queda.
    """
    if abs(cte_mm) < 100.0 or dh_deg < 25.0:
        return True
    return min(wall_mm, sign_mm, island_mm) < 40.0


def _grip_pwm(steer_deg: float) -> int:
    """PWM que aguanta el agarre medido (2400 mm/s²) en el radio de este volante.

    La cuerda solo suelta el 110 si esto llega al PWM máximo: a tope (R~134)
    255 derrapa y la salida queda abierta (n5 s21 roza al estacionar).
    """
    st = math.radians(min(abs(float(steer_deg)), float(C.MAX_WHEEL_STEER_DEG)))
    if st < math.radians(5.0):
        return int(getattr(C, "ROUTE_PROFILE_MAX_PWM", 255))
    v = math.sqrt(2400.0 * float(C.WHEELBASE_MM) / math.tan(st))
    K = float(getattr(C, "ROUTE_PROFILE_K_MM_S_PER_PWM", 3.5))
    pwm0 = float(getattr(C, "ROUTE_PROFILE_PWM0", 25.0))
    pwm = int(v / K + pwm0)
    lo = int(getattr(C, "ROUTE_CTE_URGENT_PWM", 110))
    hi = int(getattr(C, "ROUTE_PROFILE_MAX_PWM", 255))
    return max(lo, min(hi, pwm))


def _x_sola(plan_seats: dict, conf: dict) -> list:
    """X no confirmadas en una recta con otra señal confirmada: ninguna carta las deja (la X va sola)."""
    return [k for k in plan_seats if k not in conf and k[1].startswith("X")
            and any(sec == k[0] and seat != k[1] for sec, seat in conf)]


def _rv_mando(rv) -> int:
    """PWM de la Pi (escala del N20, puede pasar de 255) -> PWM del ESP con la escala de mando N30
    (vMando: igual hasta ROUTE_MANDO_CODO_PWM, recto hasta ROUTE_MANDO_V_255 a 255). None = sin traducir."""
    v255 = getattr(C, "ROUTE_MANDO_V_255", None)
    codo = float(getattr(C, "ROUTE_MANDO_CODO_PWM", 155))
    if v255 is None or rv <= codo:
        return int(min(rv, 255))
    k, p0 = float(C.ROUTE_MANDO_K), float(C.ROUTE_MANDO_PWM0)
    vc = k * (codo - p0)
    return int(min(255, round(codo + (k * (rv - p0) - vc) * (255.0 - codo) / (float(v255) - vc))))


def _chord_ahead(follower, ahead_mm: float = 500.0) -> tuple[float]:
    """Cuánto dobla la ruta (grados) en los próximos ahead_mm."""
    r = follower.route
    n = len(r.kappa)
    i = max(follower.i, 0)
    step = r.length_mm / n
    k = (i + max(1, int(round(ahead_mm / max(step, 1e-9))))) % n
    dh = abs((float(r.heading_deg[k]) - float(r.heading_deg[i]) + 180.0) % 360.0 - 180.0)
    return (dh,)


def _pursuit_kappa(route, idx, lookahead_mm, left_f=None):
    """|κ| del pure pursuit parado en idx, mirando lookahead_mm sobre la ruta.

    Misma cuenta que rutaSteer del ESP: blanco a lookahead fijo, κ = 2·lateral/ld².
    Un pico de κ más corto que el lookahead no lo pide el servo.
    """
    n = len(route.x)
    step = route.length_mm / max(n, 1)
    ahead = max(1, int(round(float(lookahead_mm) / max(step, 1e-9))))
    j = np.asarray(idx, dtype=int) % n
    q = (j + ahead) % n
    h = np.radians(route.heading_deg[j])
    dx = route.x[q] - route.x[j]
    dy = route.y[q] - route.y[j]
    fwd = dx * np.sin(h) + dy * np.cos(h)
    right = dx * np.cos(h) - dy * np.sin(h)
    k = 2.0 * right / np.maximum(fwd * fwd + right * right, 1.0)
    f = left_f or getattr(C, "ROUTE_PROFILE_LEFT_K_FACTOR", None)   # el carro agarra menos a la izquierda: κ izquierda cuenta más
    return np.abs(k) * (np.where(k < 0.0, float(f), 1.0) if f else 1.0)


def _prm_for(unknown, tc=0.0):
    """Mapa completo: no comprar arco hasta 140 mm (arquea la recta hacia la pared).

    Con asientos sin ver se queda el margen de config. Semilla 21 ruido 2 chocó
    Red N/T4 en la vuelta 1 cuando el margen bajaba también ahí.
    """
    prm = _route_params()
    l1s = getattr(C, "ROUTE_L1_SOFT_CLEAR_MM", None)
    if unknown and l1s is not None and float(tc or 0) >= 1.0:
        prm.soft_clear_mm = float(l1s)   # vuelta 1 tras la salida: margen propio (en tc=0 rompe la salida: s3/s33/s45)
    if float(tc or 0) < 1.0:
        # salida del cajón (tc0) no se toca: V20/V60 chocaban S/T2 rojo al salir (acomodo 9)
        prm.w_view_far = prm.w_dodge = 0.0
        prm.rival_corner = 0
    if unknown and float(tc or 0) < 4.0:
        prm.l1_island_mm = float(getattr(C, "ROUTE_L1_ISLAND_MM", 0.0) or 0.0)   # solo vuelta 1: en la 2 empujaba hacia S/T1 verde (banco isla350 4/66)
    if not unknown or (bool(getattr(C, "ROUTE_SUAVIZA_L1", False)) and float(tc or 0) >= 1.0):
        prm.suaviza_mm = float(getattr(C, "ROUTE_SUAVIZA_MM", 0.0) or 0.0)
        prm.suaviza_fija = bool(getattr(C, "ROUTE_SUAVIZA_FIJA", False))
        prm.suaviza_extra = float(getattr(C, "ROUTE_SUAVIZA_EXTRA_MM", 0.0) or 0.0)
        prm.suaviza_pp_mm = float(getattr(C, "ROUTE_SUAVIZA_PP_MM", 0.0) or 0.0)
    if not unknown:
        prm.soft_clear_mm = float(getattr(C, "ROUTE_FULL_SOFT_CLEAR_MM", 100.0))
        for k in ("w_kappa", "w_clear"):   # mapa completo: ROUTE_FULL_W_KAPPA / ROUTE_FULL_W_CLEAR pisan el peso
            v = getattr(C, "ROUTE_FULL_" + k.upper(), None)
            if v is not None:
                setattr(prm, k, float(v))
        prm.sign_extra_mm = float(getattr(C, "ROUTE_FULL_SIGN_EXTRA_MM", 0.0) or 0.0)
        if getattr(C, "ROUTE_FULL_HARD_CLEAR_MM", None) is not None:
            prm.hard_clear_mm = float(C.ROUTE_FULL_HARD_CLEAR_MM)
    return prm


def _route_params():
    """Parámetros del planificador con lo ajustable desde config.py."""
    K = float(getattr(C, "ROUTE_PROFILE_K_MM_S_PER_PWM", 3.5))
    pwm0 = float(getattr(C, "ROUTE_PROFILE_PWM0", 25.0))
    return RR.RouteParams(
        w_kappa=float(getattr(C, "ROUTE_W_KAPPA", 3.0e4)),
        d_step=float(getattr(C, "ROUTE_D_STEP", 20.0)),
        hard_clear_mm=float(getattr(C, "ROUTE_HARD_CLEAR_MM", 55.0)),
        soft_clear_mm=float(getattr(C, "ROUTE_SOFT_CLEAR_MM", 140.0)),
        w_clear=float(getattr(C, "ROUTE_W_CLEAR", 8.0)),
        corner_exit_clear_mm=float(getattr(C, "ROUTE_CORNER_EXIT_CLEAR_MM", 0.0)),
        corner_exit_inside_extra_mm=float(getattr(C, "ROUTE_CORNER_EXIT_INSIDE_EXTRA_MM", 0.0)),
        time_cost=bool(getattr(C, "ROUTE_TIME_COST", False)),
        # ROUTE_PLAN_VMIN_PWM: piso de velocidad que ve la DP (con BASE_PWM=255 el costo de tiempo no distingue curvas).
        v_min_mm_s=K * (float(getattr(C, "ROUTE_PLAN_VMIN_PWM", None) or getattr(C, "ROUTE_PROFILE_BASE_PWM", 155)) - pwm0),
        v_max_mm_s=K * (float(getattr(C, "ROUTE_PROFILE_MAX_PWM", 255)) - pwm0),
        a_lat_mm_s2=float(getattr(C, "ROUTE_PROFILE_A_LAT_MM_S2", 1500.0)),
        w_visible=float(getattr(C, "ROUTE_W_VISIBLE", 60.0)),
        # Vista que premia la DP (vuelta 1, asientos sin ver). orillas542: con 550 mm la ruta mostraba el verde 50 de
        # E/T1 hasta 560 mm saliendo de la esquina; con 1000 mm (el alcance de SURPRISE_SPECIAL_MAX) desde ~810 mm.
        view_min_mm=float(getattr(C, "ROUTE_DP_VIEW_MIN_MM", 250.0)),
        view_max_mm=float(getattr(C, "ROUTE_DP_VIEW_MAX_MM", 550.0)),
        view_half_deg=float(getattr(C, "ROUTE_DP_VIEW_HALF_DEG", 40.0)),
        w_unknown_near=float(getattr(C, "ROUTE_W_UNKNOWN_NEAR", 1.5)),
        w_l1_island=float(getattr(C, "ROUTE_L1_W_ISLAND", 20.0)),
        w_dodge=float(getattr(C, "ROUTE_DP_W_DODGE", 0.0) or 0.0),
        dodge_ok_mm=float(getattr(C, "ROUTE_DP_DODGE_OK_MM", 260.0)),
        dodge_from_mm=float(getattr(C, "ROUTE_DP_DODGE_FROM_MM", 600.0)),
        dodge_to_mm=float(getattr(C, "ROUTE_DP_DODGE_TO_MM", 1400.0)),
        w_view_far=float(getattr(C, "ROUTE_DP_W_VIEW_FAR", 0.0) or 0.0),
        view_far_entry=bool(getattr(C, "ROUTE_DP_VIEW_FAR_ENTRY", False)),
        rival_corner=int(getattr(C, "ROUTE_DP_RIVAL_CORNER", 0) or 0),
        w_center=float(getattr(C, "ROUTE_DP_W_CENTER", 40.0)),
        center_band_mm=float(getattr(C, "ROUTE_DP_CENTER_BAND_MM", 80.0)),
        center_u0=float(getattr(C, "ROUTE_DP_CENTER_U0_MM", 600.0)),
        center_u1=float(getattr(C, "ROUTE_DP_CENTER_U1_MM", 1600.0)),
        view_far_half_deg=float(getattr(C, "ROUTE_DP_VIEW_FAR_HALF_DEG", 35.0)),
    )


def _ack_est(ack):
    if not ack or "est=" not in ack:
        return None
    return ack.split("est=", 1)[1][:1]


def _pwm(name):
    """Tope de PWM de `name`; None en config = ROUTE_SLOW_PWM."""
    v = getattr(C, name, None)
    if v is not None:
        return int(v)
    return int(getattr(C, "ROUTE_SLOW_PWM", 100))


def _cam_sees(cx, cy, fx, fy, sx, sy, tan_h, rng) -> bool:
    """Asiento dentro del campo y alcance de la cámara y no tapado por la isla (segmento cámara-asiento)."""
    dx, dy = sx - cx, sy - cy
    fwd = dx * fx + dy * fy
    lat = dx * fy - dy * fx
    if fwd <= 0.0 or abs(lat) > fwd * tan_h or math.hypot(dx, dy) > rng:
        return False
    h = INNER_HALF_MM
    # shortcut: muestreo de 12 puntos del segmento contra el cuadrado de la isla (lados de 1 m, señales a >= 400 mm)
    return not any(abs(cx + dx * t) < h and abs(cy + dy * t) < h for t in np.linspace(0.05, 0.95, 12))


_COL = {"T4": 0, "T2": 0, "X2": 1, "X1": 1, "T3": 2, "T1": 2}    # columna (w 1000/1500/2000)


def _stall_far_along(parking: str, direction: str, park_w: float) -> float:
    """Along (eje del carril en el sentido de carrera, 0 = centro de la recta; alongSalidaMm del ESP)
    de la madera del cajón que queda más adelante: la primera que encuentra el escaneo al regresar."""
    from .wro_field import _barrier_corners, _heading
    h = math.radians(_heading(parking, direction))
    fx, fy = math.sin(h), math.cos(h)
    return max(px * fx + py * fy for b in _barrier_corners(parking, park_w) for px, py in b)


def _park_far_signal_along(dm) -> float | None:
    """Along del asiento interior en la salida lejana del cajón, si hay señal confirmada."""
    if not int(getattr(C, "ROUTE_PARK_FAR_SIGNAL", 0) or 0):
        return None
    from .wro_field import SEATS, _heading, section_to_world
    far = "T1" if dm.direction == "CW" else "T2"
    conf = getattr(dm, "confirmed", {}) or {}
    if conf.get((dm.parking, far)) is None:
        return None
    h, w = SEATS[far]
    x, y = section_to_world(dm.parking, h, w)
    hd = math.radians(_heading(dm.parking, dm.direction))
    return x * math.sin(hd) + y * math.cos(hd)


def _park_far_blocking_along(dm, free=()) -> float | None:
    """Along de la señal de la salida lejana del cajón si la ruta pasa por adentro de ella (roja en CW, verde en CCW):
    tapa el lado de la pared, y el ESP no debe acercarse a la pared con la nariz hacia ella (pk_CW_1200_RR).
    free: señales del final que no son la entrada de la recta: se planean por el lado de la pared, sin pgn (orillas528)."""
    from .wro_field import SEATS, _heading, section_to_world
    far = "T1" if dm.direction == "CW" else "T2"
    if (dm.parking, far) in free:
        return None
    col = (getattr(dm, "confirmed", {}) or {}).get((dm.parking, far))
    if col != ("Red" if dm.direction == "CW" else "Green"):
        return None
    x, y = section_to_world(dm.parking, *SEATS[far])
    hd = math.radians(_heading(dm.parking, dm.direction))
    return x * math.sin(hd) + y * math.cos(hd)


def _final_box(plan_seats, parking, direction):
    """(entrada, libres) de la recta del cajón tras la vuelta 3. entrada = (along, color) del asiento de entrada
    (T1 en CCW, T2 en CW; el primero que encuentra el carro) o None si está vacío; libres = las demás señales de la
    recta (X1 y la lejana), que no obligan lado (orillas530: con solo W/X1 verde, X1 no es la entrada)."""
    sign = 1 if direction == "CW" else -1   # en sentido de carrera, T1 y T2 intercambian sus posiciones
    seat_in = "T2" if direction == "CW" else "T1"
    entry, free = None, set()
    for (section, seat), color in plan_seats.items():
        if section != parking or seat not in SEATS:
            continue
        if seat == seat_in:
            entry = (sign * (SEATS[seat][1] - OUTER_HALF_MM), color)
        else:
            free.add((section, seat))
    return entry, free


def _park_geom_flag(dm, tc, pose=None, pka=None) -> int:
    """pge (ROUTE_PARK_GEOM_EXT): 1 si la senal de ENTRADA del cajon (T2 en CW, T1 en CCW) es verde."""
    mode = int(getattr(C, "ROUTE_PARK_GEOM_EXT", 0) or 0)
    if mode <= 0:
        return 0
    if float(tc or 0) < float(getattr(C, "ROUTE_PARK_GEOM_TC", 12)):
        return 0   # solo tras la esquina 12: la línea al ESP no cambia en las vueltas 1-3
    if pose is None or pka is None:
        return 0
    from .wro_field import _heading
    h = math.radians(_heading(dm.parking, dm.direction))
    # s16: pge solo tras pka llegaba ya lejos; adelantar PGE_BEFORE_MM (ESP early pasa).
    if pose[0] * math.sin(h) + pose[1] * math.cos(h) < float(pka) - float(getattr(C, "ROUTE_PARK_GEOM_PGE_BEFORE_MM", 600) or 0):
        return 0
    order = ("T2", "X1", "T1") if dm.direction == "CW" else ("T1", "X1", "T2")
    conf = getattr(dm, "confirmed", {}) or {}
    for seat in order:
        col = conf.get((dm.parking, seat))
        if col is not None:
            return 1 if col == "Green" else 0
    return 0


_WARM_DONE = False


def warm_plan() -> None:
    """Llena las cachés del planificador (geometría de la DP ~2 s en la Pi 5, vistas y holguras de los 24 asientos)
    en los dos sentidos. Se llama una vez al crear el runtime (antes de armar), no en el primer plan de la carrera."""
    global _WARM_DONE
    if _WARM_DONE or not getattr(C, "ROUTE_WARM_PLAN", False):
        return
    _WARM_DONE = True
    unk = [(sec, seat) for sec in SECTIONS_CW for seat in SEATS]
    for d in ("CW", "CCW"):
        RR.plan(d, {}, None, prm=_route_params(), unknown=unk)

_WARMED = False


def warm_caches() -> None:
    """Llena _GEOM/_STATIC_CACHE (solo dependen de direccion y parametros) antes de armar: el primer plan tarda ~2 s en la Pi."""
    global _WARMED
    if _WARMED:
        return
    _WARMED = True
    for d in ("CW", "CCW"):
        RR.plan(d, {}, None, prm=_route_params())
        RR.plan(d, {}, None, prm=_prm_for([]))


def pix_line_delta(pix, pose, axis, direction, fwd_add: float = 0.0, *, blind=False):
    """(δ, texto) de la cinta vista en `pix` (pixeles BEV) con el carro en `pose` (x, y, rumbo°), o None.
    Ver RouteMode._pix_line_vote. Función suelta para re-probarla offline con los BEV grabados."""
    pix = np.asarray(pix, float)
    a = np.asarray(axis, float)
    fwd = (float(C.ROBOT_BEV_Y) - pix[:, 1]) * C.MM_PER_PX + float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0)) + fwd_add
    lat = (pix[:, 0] - float(C.ROBOT_BEV_X)) * C.MM_PER_PX
    span = PARK_W_MAX - PARK_W_MIN
    mg = float(getattr(C, "ROUTE_FIX_LINE_RANGE_MARGIN_MM", 150.0))
    lo, hi = (-mg, span + mg) if direction == "CW" else (-span - mg, mg)
    win = float(getattr(C, "ROUTE_FIX_PIX_LINE_W_MM", 30.0))
    min_n = int(getattr(C, "ROUTE_FIX_LINE_MIN_PIX", 25))
    min_span = float(getattr(C, "ROUTE_FIX_PIX_LINE_SPAN_MM", 100.0))
    if blind:
        # Al terminar la maniobra solo se ve un tramo de la cinta de canto.
        # Exige más píxeles para aceptar ese tramo corto en el ajuste geométrico.
        min_n = max(min_n, 100)
        min_span = min(min_span, 80.0)
    # Con la línea entera (no un punto) la cinta empinada de CCW (|n·a| 0.5) también sirve: el error
    # lateral de la pose se multiplica x1.7, pero tras la S queda en ~2-3 cm (2026-11-21).
    min_na = float(getattr(C, "ROUTE_FIX_PIX_LINE_MIN_NA", 0.45))
    dh_max = float(getattr(C, "ROUTE_FIX_PIX_LINE_DH_DEG", 6.0))
    dh_step = float(getattr(C, "ROUTE_FIX_PIX_LINE_DH_STEP", 1.0))
    segs = []
    for (sx, sy), (ex, ey) in orange_segments():
        u = np.array([ex - sx, ey - sy], dtype=float); u /= np.linalg.norm(u)
        n = np.array([-u[1], u[0]])
        if abs(float(n @ a)) >= min_na:
            segs.append((u, n, float(n @ np.array([sx, sy]))))
    best = None
    for dh in np.arange(-dh_max, dh_max + 1e-6, dh_step):
        h = math.radians(pose[2] + float(dh))
        P = np.column_stack([pose[0] + fwd * math.sin(h) + lat * math.cos(h),
                             pose[1] + fwd * math.cos(h) - lat * math.sin(h)])
        for u, n, ns in segs:
            d = (ns - P @ n) / (n @ a)
            ok = (d >= lo) & (d <= hi)
            if ok.sum() < min_n:
                continue
            ds = np.sort(d[ok])
            j = np.searchsorted(ds, ds + win, side="right")
            cnt = j - np.arange(len(ds))
            i = int(np.argmax(cnt))
            c = int(cnt[i])
            if c < min_n or (best is not None and c <= best[0]):
                continue
            sel = ok & (d >= ds[i]) & (d <= ds[i] + win)
            t = P[sel] @ u
            sp = float(np.percentile(t, 95) - np.percentile(t, 5))
            best = (c, float(np.median(d[sel])), float(dh), sp, int(ok.sum()))
    if best is None:
        return None
    c, dmed, dh, sp, tot = best
    if sp < min_span:
        return None
    bias = float(getattr(C, "ROUTE_FIX_PIX_DELTA_BIAS_MM", 0.0))
    return dmed + bias, f"n={c}/{tot} largo={sp:.0f} dh={dh:+.0f}"


class RouteMode:
    def __init__(self) -> None:
        if getattr(C, "ROUTE_WARM", False):
            warm_caches()
        self.route = None
        self.follower = None
        self.loc = None
        self.key = None
        self.upload: list[str] = []
        self._upload_full: list[str] = []   # la subida completa, para reenviarla
        self._rte_n = None           # puntos del último RTE mandado, hasta que el ACK traiga rn igual
        self._rte_wait = 0
        self.n_retries = 0
        self.esp_route = None        # última ruta completa en el ESP (tras su RTE)
        self.empty: set = set()
        self._x2_ded_logged = False  # ROUTE_CARD_X2_DEDUCE: el print sale una vez
        self.view_count: dict = {}
        self.rv = None
        self._rv_last = None
        self.visible: set = set()
        self.stopped = 0
        self.last_print = None
        self.n_plans = 0
        self._step_frame = 0
        self._plan_frame = None
        self._l23_entry_cap = None
        self._job = None
        self._swap_left = 0
        self._job_key = None
        self._job_out = None
        self._job_conf = {}
        self._job_unknown = []
        self._job_shift = 0.0
        self._delay_left = None      # frames que faltan para adoptar el plan retrasado (ROUTE_PLAN_DELAY_S)
        self.pi_steer = False        # ps=1: el ESP gira con el obs de la Pi (ruta nueva) mientras sube
        self.pi_wheel = 0.0          # pw=: rueda (deg, + = derecha) de la Pi con la ruta nueva, para ps=1
        self.late_dodge = False      # ld=1: confirmado tarde y lejos de la ruta nueva -> el ESP gira más (RUTA_TARDE_GANANCIA)
        self._delay_plan = None
        # Arranque ciego
        self.blind = bool(getattr(C, "ROUTE_START_BLIND", False))
        self.fix = None              # StartFix mientras no se sabe el avance
        self.orange = None           # estado de la línea naranja (OrangeLineTracker) del frame
        self._pend_n = 0             # cuadros esperando evidencia del cajón con la media plana
        self._fix_n_votes = 99
        self._line_d: list = []      # δ por lectura de la línea naranja (ROUTE_FIX_LINE)
        self._line_vote_src: list[str] = []  # fuente de cada voto en _line_d (recta, pix, linea, azul)
        self._post_blue_d: list[float] = []  # votos de la cinta azul tras fijar el arranque (_post_blue)
        self._post_blue_done = False
        self._fix_hist: list[tuple[int, float, float]] = []   # (informativas, pico, masa) por cuadro antes de fijar
        self._pix_ok = None          # None = aún no se sabe si la cinta de esta recta sirve para pixeles
        self.fixed = not self.blind
        self.shift = 0.0             # δ aplicado: verdad = supuesto + δ·w de la recta del cajón
        self.axis = (0.0, 0.0)
        self.maneuver_loc = None     # pose del visor durante E/G
        self._park_refine = None
        self._park_vision = ParkVision(match_mm=135 if C.ROUTE_PARK_OBS_PRIOR else 90) if (C.ROUTE_PARK_VISION_REF or C.ROUTE_PARK_OBS_PRIOR) else None
        self._park_landmark = ParkLandmark() if C.ROUTE_PARK_LANDMARK_REF else None
        self._park_landmark_delta = None
        self._park_observer = None
        self._park_observed = None
        self._park_refined_w = None
        self.park_w = None           # w0 del cajón en uso (supuesto o medido)
        _pf = getattr(C, "ROUTE_PRUEBA_CAJON_FILE", None)
        self._prueba_cajon = bool(_pf) and os.path.exists(str(_pf))
        self._prueba_n = 0
        if self._prueba_cajon:
            print(f"[PRUEBA] modo salida del cajón ({_pf}): se para al ubicar el cajón", flush=True)
        self.route_shift = 0.0       # marco de self.route
        self.esp_shift = 0.0         # marco de la ruta activa en el ESP
        self.upload_shift = 0.0      # marco de la ruta que se está subiendo
        self.hold = False            # detenido hasta que la ruta nueva llegue al ESP
        self._def_seen = 0
        self._pre_dets: list = []    # (w, color, dist a la cámara) en la fila interior
        self._pre_poses: list = []
        self._fence = None
        self._pre_key = None
        self._pre_stop = 0
        self.frame = None            # frame de perspectiva BGR (SEAT_ROI_LOG)
        self.bev = None              # BEVTransformer del runtime (H_inv para la ROI)
        self._roi_t = 0
        self._roi_err = False
        self._roi_prev = None       # (rumbo, frame) del último frame medido (yaw)
        self._col_err = False
        self._dump_n = 0             # frames volcados a SEAT_ROI_DUMP_DIR
        self.roi_color: dict = {}    # (sec, columna) -> "Red"/"Green" por ROI (ROUTE_SEAT_ROI)
        self._col_run: dict = {}     # (sec, columna) -> (clase, frames seguidos) (ROUTE_SEAT_ROI)
        self.color_ranges = None     # rangos HSV de Vision del runtime (None -> COLOR_RANGES)

    # ── asientos ──────────────────────────────────────────────────────────
    def _resolved(self, dm) -> tuple[dict, set]:
        conf = dict(dm.confirmed)
        self.empty -= set(conf)      # un asiento confirmado ya no puede estar vacío
        empty = set(self.empty)
        for seat in PARKING_FORBIDDEN_SEATS:
            if (dm.parking, seat) not in conf:
                empty.add((dm.parking, seat))
        for sec in SECTIONS_CW:
            if not any(sc == sec for (sc, _s) in conf):
                # Toda recta tiene al menos una señal: si los 6 asientos
                # quedaron "vacíos" la visión se la perdió; se vuelven a mirar.
                if all((sec, s) in empty for s in SEATS):
                    for s in SEATS:
                        if (sec, s) in self.empty:
                            self.empty.discard((sec, s))
                            empty.discard((sec, s))
                            self.view_count[(sec, s)] = 0
        empty |= self._rule_empty(conf)
        if getattr(C, "ROUTE_CARD_X2_DEDUCE", False) and not any((sec, "X2") in conf for sec in SECTIONS_CW):
            # la cinta X2 nunca va en la recta del cajón (PARKING_FORBIDDEN_SEATS)
            resolved = [sec for sec in SECTIONS_CW if all((sec, s) in conf or (sec, s) in empty for s in SEATS)]
            cand = [sec for sec in SECTIONS_CW if sec != dm.parking and sec not in resolved
                    and not any((sec, s) in conf for s in SEATS if s != "X2") and (sec, "X2") not in empty]
            if len(cand) == 1:
                last = cand[0]
                empty |= {(last, s) for s in SEATS if s != "X2"}
                if not self._x2_ded_logged:
                    self._x2_ded_logged = True
                    print(f"[ROUTE] carta X2: {last} solo X2 (deducido)", flush=True)
        return conf, empty

    def _half_seen(self, dm, conf, empty, prov, roi_seats):
        """(fantasmas de fila {asiento: color}, asientos medio vistos) de los provisionales (ROUTE_HALF_SEEN).
        Lo provisional solo AGREGA obstáculos; quitar asientos por las reglas de la recta ("X va sola") queda para lo
        confirmado (_resolved): dos votos mal leídos de E/T4 en E/X1 vaciaban E/T1 y el carro llegaba tarde a ella."""
        ghosts, half_seats = {}, set()
        tol = float(getattr(C, "ROUTE_HALF_ROW_TOL_MM", 150.0))
        rows = getattr(dm, "row_candidates", None)
        for (sec, seat), col in prov.items():
            if (sec, seat) in roi_seats:
                continue
            half_seats.add((sec, seat))
            cands = rows(sec, seat, col, tol) if rows is not None else [seat]
            for other in cands:
                twin_ = (sec, other)
                if other == seat or twin_ in conf or twin_ in empty or prov.get(twin_, col) != col:
                    continue
                ghosts[twin_] = col
                half_seats.add(twin_)
        return ghosts, half_seats

    def _rule_empty(self, seats: dict) -> set:
        """Asientos que las reglas de la recta dejan vacíos, dado {(sec, asiento): color}."""
        out = set()
        for sec in SECTIONS_CW:
            mine = [s for (sc, s) in seats if sc == sec]
            if not mine:
                continue
            cols = {_COL[s] for s in mine}
            for seat in SEATS:
                if (sec, seat) in seats:
                    continue
                # X va sola; nunca dos en la misma columna; máximo dos por recta.
                if (any(s.startswith("X") for s in mine) or seat.startswith("X")
                        or _COL[seat] in cols or len(mine) >= 2):
                    out.add((sec, seat))
        return out

    def _all_seats(self):
        return [(sec, seat) for sec in SECTIONS_CW for seat in SEATS]

    def _update_views(self, conf, empty, pose) -> None:
        """Cuenta frames con cada asiento sin resolver a buena vista de la cámara."""
        x, y, hd = pose
        h = math.radians(hd)
        fx, fy = math.sin(h), math.cos(h)
        cam_fwd = float(getattr(C, "CAMERA_FWD_MM", 140.0))
        cx, cy = x + fx * cam_fwd, y + fy * cam_fwd
        known = [section_to_world(s, *SEATS[t]) for (s, t) in conf]
        self.visible = set()
        tan_b = math.tan(math.radians(float(getattr(C, "ROUTE_VIEW_HALF_DEG", 40.0))))
        for key in self._all_seats():
            if key in conf or key in empty:
                continue
            sx, sy = section_to_world(key[0], *SEATS[key[1]])
            dx, dy = sx - cx, sy - cy
            fwd = dx * fx + dy * fy
            lat = dx * fy - dy * fx
            # Donde la visión confirma de verdad: cerca (distancia a la cámara)
            # y no muy de lado. Más lejos una señal real no alcanza a votarse y
            # se daba por vacía (semilla 50: verde a 1.44 m).
            if not (fwd >= 250.0 and math.hypot(fwd, lat) <= float(getattr(C, "ROUTE_VIEW_MAX_MM", 1000.0))
                    and abs(lat) <= fwd * tan_b):
                continue
            # tapado por una señal conocida en la línea de vista
            dist = math.hypot(dx, dy)
            hidden = False
            for kx, ky in known:
                ex, ey = kx - cx, ky - cy
                t = (ex * dx + ey * dy) / max(dist * dist, 1.0)
                if 0.0 < t < 1.0 and abs(ex * dy - ey * dx) / max(dist, 1.0) < 60.0:
                    hidden = True
                    break
            if hidden:
                continue
            self.visible.add(key)
            n = self.view_count.get(key, 0) + 1
            self.view_count[key] = n
            if n >= int(getattr(C, "ROUTE_EMPTY_FRAMES", 16)):
                self.empty.add(key)

    def _roi_yaw(self, pose) -> float:
        """Avanza el contador de frames de ROI; devuelve el yaw (grados/frame) desde el frame anterior."""
        self._roi_t += 1
        yaw = float("nan")
        hd = pose[2]
        if self._roi_prev is not None:
            dh = (hd - self._roi_prev[0] + 180.0) % 360.0 - 180.0
            yaw = dh / max(self._roi_t - self._roi_prev[1], 1)
        self._roi_prev = (hd, self._roi_t)
        return yaw

    def _seat_roi(self, conf, empty, pose) -> bool:
        """Clasificación en la imagen (lap1): [ROI]/[COL] con SEAT_ROI_LOG y, con ROUTE_SEAT_ROI, la compuerta por columna. True si cambió self.empty."""
        use = bool(getattr(C, "ROUTE_SEAT_ROI", False))
        log = bool(getattr(C, "SEAT_ROI_LOG", False))
        if not ((use or log) and self.frame is not None and self.bev is not None
                and self.bev.is_calibrated and self.fixed):
            self._col_run = {}
            return False
        yaw = self._roi_yaw(pose)
        if log:
            self._log_seats(conf, empty, pose)
        try:
            cols = self._classify_columns(conf, empty, pose, yaw)
            if log:
                self._log_columns(cols, pose)
        except Exception as e:
            self._col_run = {}
            if not self._col_err:
                self._col_err = True
                print(f"[COL] error: {e!r}", flush=True)
            return False
        if not use:
            return False
        before = set(self.empty)
        self._col_gate(cols, conf, empty)
        return self.empty != before

    def _log_seats(self, conf, empty, pose) -> None:
        """SEAT_ROI_LOG: [ROI] por asiento de frente a la cámara (solo medición)."""
        from .seat_roi import classify, seat_span
        try:
            x, y, hd = pose
            h = math.radians(hd)
            fx, fy = math.sin(h), math.cos(h)
            cam_fwd = float(getattr(C, "CAMERA_FWD_MM", 140.0))
            cx, cy = x + fx * cam_fwd, y + fy * cam_fwd
            known = [section_to_world(s, *SEATS[t]) for (s, t) in conf]
            max_mm = float(getattr(C, "SEAT_ROI_MAX_MM", 3500.0))
            for key in self._all_seats():
                sx, sy = section_to_world(key[0], *SEATS[key[1]])
                dx, dy = sx - cx, sy - cy
                fwd = dx * fx + dy * fy
                lat = dx * fy - dy * fx
                dist = math.hypot(dx, dy)
                if fwd < 150.0 or dist > max_mm:
                    continue
                # tapado por una señal confirmada más cercana en la línea de vista (como _update_views)
                hidden = False
                for kx, ky in known:
                    ex, ey = kx - cx, ky - cy
                    t = (ex * dx + ey * dy) / max(dist * dist, 1.0)
                    if 0.0 < t < 1.0 and abs(ex * dy - ey * dx) / max(dist, 1.0) < 60.0:
                        hidden = True
                        break
                if hidden:
                    continue
                b = math.degrees(math.atan2(lat, fwd))
                span = seat_span(self.bev.H_inv, pose, sx, sy)
                if span is None:
                    print(f"[ROI-OUT] t={self._roi_t} sec={key[0]} seat={key[1]} d={dist:.0f} b={b:.1f}",
                          flush=True)
                    continue
                (u0, v0, u1, v1), w = span
                cls, fr, fg = classify(self.frame, (u0, v0, u1, v1))
                unk = 0 if (key in conf or key in empty) else 1
                print(f"[ROI] t={self._roi_t} sec={key[0]} seat={key[1]} d={dist:.0f} b={b:.1f} "
                      f"w={w:.0f} cls={cls} fr={fr:.2f} fg={fg:.2f} unk={unk}", flush=True)
        except Exception as e:
            if not self._roi_err:
                self._roi_err = True
                print(f"[ROI] error: {e!r}", flush=True)

    def _col_occluded(self, conf, empty, pose, sec: str, col: int, win, dist: float) -> int:
        """0 si la columna se ve; 2 si la isla central la tapa; 1 si la tapa una señal más cercana
        (confirmada o sin resolver) o una columna confirmada más cercana (solape en u y v)."""
        from .seat_roi import column_window, island_hidden, seat_span
        cx, cy = pose[0] + math.sin(math.radians(pose[2])) * float(getattr(C, "CAMERA_FWD_MM", 140.0)), \
            pose[1] + math.cos(math.radians(pose[2])) * float(getattr(C, "CAMERA_FWD_MM", 140.0))
        seats = [t for t in SEATS if _COL[t] == col]
        if island_hidden(pose, sec, seats, float(getattr(C, "SEAT_COL_MARGIN_MM", 80.0)), INNER_HALF_MM):
            return 2

        def overlap(a, b):
            return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]

        for s2, t2 in self._all_seats():
            if s2 == sec and _COL[t2] == col:
                continue
            if (s2, t2) in empty:
                continue
            sx, sy = section_to_world(s2, *SEATS[t2])
            if math.hypot(sx - cx, sy - cy) >= dist:
                continue
            span = seat_span(self.bev.H_inv, pose, sx, sy)
            if span is None:
                continue
            (u0, v0, u1, v1), _w = span
            hw = 0.75 * (u1 - u0)                       # ROI x1.5 de ancho
            cu = (u0 + u1) / 2.0
            if overlap(win, (cu - hw, v0, cu + hw, v1)):
                return 1
        for s2 in SECTIONS_CW:
            for c2 in (0, 1, 2):
                if (s2 == sec and c2 == col) or not any((s2, t) in conf for t in SEATS if _COL[t] == c2):
                    continue
                cols2 = [t for t in SEATS if _COL[t] == c2]
                sx, sy = section_to_world(s2, *SEATS[cols2[0]])
                if math.hypot(sx - cx, sy - cy) >= dist:
                    continue
                box2 = column_window(self.bev.H_inv, pose, s2, cols2, float(getattr(C, "SEAT_COL_MARGIN_MM", 80.0)))
                if box2 is not None and overlap(win, box2[0]):
                    return 1
        return 0

    def _classify_columns(self, conf, empty, pose, yaw: float) -> list:
        """Clasificación de cada columna (dos asientos con el mismo w) en el frame: lista de dicts."""
        from .seat_roi import classify_window, column_sign_area, column_window
        x, y, hd = pose
        h = math.radians(hd)
        fx, fy = math.sin(h), math.cos(h)
        cam_fwd = float(getattr(C, "CAMERA_FWD_MM", 140.0))
        cx, cy = x + fx * cam_fwd, y + fy * cam_fwd
        max_mm = float(getattr(C, "SEAT_ROI_MAX_MM", 3500.0))
        margin = float(getattr(C, "SEAT_COL_MARGIN_MM", 80.0))
        res = []
        for sec in SECTIONS_CW:
            for col in (0, 1, 2):
                seats = [t for t in SEATS if _COL[t] == col]
                wx, wy = section_to_world(sec, 500.0, SEATS[seats[0]][1])
                dx, dy = wx - cx, wy - cy
                fwd = dx * fx + dy * fy
                lat = dx * fy - dy * fx
                dist = math.hypot(dx, dy)
                if fwd < 150.0 or dist > max_mm:
                    continue
                unk = sum(1 for t in seats if (sec, t) not in conf and (sec, t) not in empty)
                r = dict(sec=sec, col=col, seats=seats, d=dist, b=math.degrees(math.atan2(lat, fwd)),
                         yaw=yaw, unk=unk, win=None, full=False, area=0.0, cls="Empty", nr=0, ng=0, occ=1)
                cw = column_window(self.bev.H_inv, pose, sec, seats, margin)
                area = column_sign_area(self.bev.H_inv, pose, sec, seats, margin)
                if cw is not None and area is not None:
                    win, full = cw
                    r.update(win=win, full=full, area=area, occ=self._col_occluded(conf, empty, pose, sec, col, win, dist))
                    r["cls"], r["nr"], r["ng"] = classify_window(self.frame, win, area, self.color_ranges)
                res.append(r)
        return res

    def _log_columns(self, cols, pose) -> None:
        """SEAT_ROI_LOG: [COL] por columna. Solo medición."""
        dump_dir = getattr(C, "SEAT_ROI_DUMP_DIR", None)
        marks = [] if (dump_dir and self._roi_t % 15 == 0 and self._dump_n < 80) else None
        for r in cols:
            print(f"[COL] t={self._roi_t} sec={r['sec']} col={r['col']} d={r['d']:.0f} b={r['b']:.1f} "
                  f"yaw={r['yaw']:.2f} cls={r['cls']} nr={r['nr']} ng={r['ng']} area={r['area']:.0f} "
                  f"occ={r['occ']} unk={r['unk']}", flush=True)
            if marks is not None and r["win"] is not None:
                marks.append((r["win"], r["occ"], f"{r['sec']} {r['col']} {r['d']:.0f} {r['cls']}"))
        if marks is not None:
            self._dump_frame(dump_dir, marks, pose)

    def _col_gate(self, cols, conf, empty) -> None:
        """ROUTE_SEAT_ROI: una columna con la misma clase SEAT_ROI_FRAMES frames seguidos (y gates OK)
        marca sus asientos sin resolver como vacíos (Empty) o guarda su color (Red/Green)."""
        n_need = int(getattr(C, "SEAT_ROI_FRAMES", 3))
        max_mm = float(getattr(C, "SEAT_ROI_USE_MAX_MM", 1800.0))
        max_yaw = float(getattr(C, "SEAT_ROI_MAX_YAW", 1.0))
        max_b = float(getattr(C, "SEAT_ROI_MAX_BEARING", 40.0))
        run = {}                                  # contadores de este frame: un frame sin gates los reinicia
        for r in cols:
            key = (r["sec"], r["col"])
            if not (r["full"] and r["occ"] == 0 and r["d"] <= max_mm and abs(r["yaw"]) <= max_yaw
                    and abs(r["b"]) <= max_b and r["unk"] > 0 and r["cls"] in ("Red", "Green", "Empty")):
                continue
            prev = self._col_run.get(key)
            n = prev[1] + 1 if prev is not None and prev[0] == r["cls"] else 1
            run[key] = (r["cls"], n)
            if n < n_need:
                continue
            if r["cls"] == "Empty":
                self.empty.update((r["sec"], t) for t in r["seats"] if (r["sec"], t) not in conf and (r["sec"], t) not in empty)
                self.roi_color.pop(key, None)
            elif getattr(C, "SEAT_ROI_COLOR", False):
                self.roi_color[key] = r["cls"]
        self._col_run = run

    def _dump_frame(self, dump_dir: str, marks, pose) -> None:
        """SEAT_ROI_DUMP_DIR: frame con las ventanas de columna y el pie de cada asiento (diagnóstico)."""
        from .seat_roi import seat_span
        os.makedirs(dump_dir, exist_ok=True)
        img = self.frame.copy()
        for key in self._all_seats():
            sx, sy = section_to_world(key[0], *SEATS[key[1]])
            span = seat_span(self.bev.H_inv, pose, sx, sy)
            if span is not None:
                (u0, _v0, u1, v1), _w = span
                cv2.circle(img, (int((u0 + u1) / 2), int(v1)), 3, (255, 255, 0), -1)
        for (x0, y0, x1, y1), occ, label in marks:
            color = (128, 128, 128) if occ else (0, 255, 255)
            cv2.rectangle(img, (x0, y0), (x1, y1), color, 1)
            cv2.putText(img, label, (x0, max(y0 - 2, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.3, color, 1)
        cv2.imwrite(os.path.join(dump_dir, f"f{self._roi_t}.png"), img)
        cv2.imwrite(os.path.join(dump_dir, f"f{self._roi_t}_raw.png"), self.frame)
        self._dump_n += 1

    def _observe_park_prior(self, dm, tc, ack, pose, odom):
        if self._park_observer is None:
            self._park_observer = ParkRefineCorroborated(dm.parking, dm.direction, self.park_w)
        fresh = self._park_observer.update(tc, ack, pose, odom)
        if tc < 11 or (not fresh and self._park_observed is not None):
            return
        observed = self._park_observer.estimate()
        if (observed and (observed.passes >= 2 or observed.final_echo)
                and observed != self._park_observed):
            self._park_observed = observed
            print(f"[PARKREF ToF] along={observed.far_along} passes={observed.passes}", flush=True)

    # ── paso por frame ────────────────────────────────────────────────────
    def step(self, dm, est: str | None, ack: str | None, armed: bool):
        """(obs normalizado o None, sufijo del V2, línea de subida o None)."""
        self._step_frame += 1
        # El gemelo sustituye este reloj cuando TWIN_RELOJ_SIM=1.
        frame_time = time.monotonic() if C.ROUTE_FIX_MAX_YAW_RATE_DPS is not None else None
        if C.ROUTE_MOTOR_CURVE_LIVE:
            mv = _ack_num(ack or "", "vb")
            now = time.monotonic()
            if mv is not None:
                self._motor_vbat_ack = (mv / 1000.0 if 9000 <= mv <= 13500 else None, now)
        tc = _ack_num(ack or "", "tc")
        replan_frames = getattr(C, "ROUTE_L23_ENTRY_REPLAN_FRAMES", None)
        if tc == 4 and self._l23_entry_cap is None:
            self._l23_entry_cap = replan_frames is None or (
                self._plan_frame is not None and self._step_frame - self._plan_frame <= replan_frames
            )
        self._rv_last = 255 if self.rv is None else self.rv   # último mando (ROUTE_UPLOAD_RAMP_PWM)
        self.rv = None
        ack_est = _ack_est(ack)
        if (C.LOC_MANEUVER_VIEW and armed and self.fixed and self.loc is not None
                and self.loc.odom is not None and ack_est in ("E", "G")):
            if self.maneuver_loc is None:
                # El ESP usa la transformación de ruta también dentro de E.
                self.maneuver_loc = copy(self.loc)
                self.maneuver_loc.x = self.loc.x.copy()
                self.maneuver_loc.P = self.loc.P.copy()
                self.maneuver_loc.last = {}
                self.maneuver_loc.n_used = self.maneuver_loc.n_rej = 0
            self.maneuver_loc.update_maneuver(ack)
        elif not armed or not C.LOC_MANEUVER_VIEW or ack_est is not None:
            self.maneuver_loc = None
        if not (armed and getattr(C, "ROUTE_FOLLOW", False)):
            return None, "", None
        if est not in ("S", "C", "R"):
            if (C.ROUTE_PARK_OBS_PRIOR and C.ROUTE_ON_ESP and self.fixed
                    and self._park_observer is not None and self.pka is not None
                    and tc == 12 and ack_est == "E" and _ack_num(ack, "pkf") == 0):
                odom = tuple(_ack_num(ack, key) for key in ("px", "py", "yaw"))
                if None not in odom:
                    self._observe_park_prior(dm, tc, ack, self.loc.pose(ack), odom)
                if self._park_observed is not None:
                    return None, f",pka={self.pka:.0f},pko={self._park_observed.far_along:.0f},pktof=1", None
            return None, "", None
        if dm.direction is None or dm.in_stall or dm._odom0 is None:
            return None, "", None
        lap1 = bool(getattr(C, "ROUTE_LAP1", True))
        conf, empty = self._resolved(dm)
        if not lap1 and len({s for (s, _t) in conf}) < 4:
            return None, "", None

        if self.loc is None:
            init = self._init_pose(dm, ack)
            if init is None:
                return None, "", None
            from .wro_field import w_axis
            self.park_w = float(getattr(dm, "park_w", PARK_W_MIN))
            self.axis = w_axis(dm.parking)
            if not self.fixed:
                self.fix = StartFix(dm.parking, dm.direction, self.park_w)
            self.loc = Localizer(conf, dm.parking, *init, park_w=self.park_w)
        # En maniobras (INICIO, giros del ESP) solo predicción: cerca de las
        # maderas y girando rápido una lectura mal asignada giraba el rumbo.
        # Sin el avance fijado, solo lecturas que no dependen de él.
        shifts = None
        if not self.fixed:
            ax, ay = self.axis
            shifts = [(float(d) * ax, float(d) * ay) for d in (self.fix.deltas[0], self.fix.deltas[-1])]
        # Parado en el cajón la pose del arranque es exacta: un ToF a 84 mm corría y +16 mm (gemelo s26).
        quieto = (getattr(C, "ROUTE_LOC_HOLD_AT_START", None) and not self.fixed
                  and _ack_num(ack or "", "px") == 0 and _ack_num(ack or "", "py") == 0)
        if getattr(C, "LOC_TOF_SIGN_MAX_MM", None) is not None:
            self.loc.set_anchors(dm.confirmed)   # solo lo que el mapa confirmó: los fantasmas de fila no anclan
        self.loc.update(ack, correct=(est in ("S", "C", "R") and ack_est in ("S", "C", "R") and not quieto),
                        shifts=shifts)
        cam_mode = getattr(C, "LOC_CAM_MODE", None)   # None / "sombra" / "on"
        if (cam_mode and self.fixed and armed and self.loc.odom is not None and ack_est == "S"
                and getattr(self, "cam_feet", None)):
            try:
                self.loc.cam_update(self.cam_feet, dm.confirmed, apply=(cam_mode == "on"), ack=ack or "")
            except Exception as e:
                print(f"[CAMLOC] error {e}", flush=True)
        self._g2_feet, self.cam_feet = self.cam_feet, None
        pose = self.loc.pose() if self.loc.odom is not None else (dm.pose_xy[0], dm.pose_xy[1], float(dm.heading))
        if self.loc.odom is not None:
            self._sync_map(dm, ack, pose)
        if not self.fixed:
            self._pre_poses.append(pose)
            # Pegado a algo (frontal <= ROUTE_FIX_STUCK_DF_CM): las llantas patinan y la odometría avanza
            # sin moverse; en la corrida 13:26 así ubicó el cajón 247 mm mal. Esas lecturas no cuentan.
            d_fx = _ack_num(ack or "", "dF")
            stuck_cm = getattr(C, "ROUTE_FIX_STUCK_DF_CM", None)
            if not (stuck_cm is not None and d_fx is not None and 0.0 < d_fx <= float(stuck_cm)):
                self.fix.update(ack, pose, frame_time)
                if getattr(C, "ROUTE_FIX_LINE", None): self._line_vote(dm, pose)
                # orillas758/761: el arranque puso el cajón 476-622 mm mal (masa 0.92) y no había con qué ver por qué.
                try:
                    _pk, _ms = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
                    self._fix_hist.append((self.fix.n_inform, float(_pk), float(_ms)))
                    print("[FIXLOG] n=%d inf=%d pose=(%.0f,%.0f,%.1f) tL=%s tR=%s tF=%s tB=%s dF=%s pico=%s masa=%.2f" % (
                    self.fix.n_frames, self.fix.n_inform, pose[0], pose[1], pose[2],
                        *(_ack_num(ack or "", k) for k in ("tL", "tR", "tF", "tB", "dF")), _pk, _ms), flush=True)
                except Exception as e:
                    print(f"[FIXLOG] error {e}", flush=True)
            delta = self.fix.converged()
            tol = getattr(C, "ROUTE_FIX_LINE_TOL_MM", None)
            if (delta is not None and tol is not None and getattr(C, "ROUTE_FIX_LINE", None)
                    and len(self._line_d) >= int(getattr(C, "ROUTE_FIX_LINE_MIN", 3))
                    and abs(float(delta) - self._line_median()) > float(tol)):
                delta = None   # la masa converge a un pico que la línea contradice: seguir leyendo
            d_f = _ack_num(ack or "", "dF")
            if (delta is not None and len(self._line_d) < int(getattr(C, "ROUTE_FIX_LINE_MIN", 3))
                    and (d_f is None or d_f > 100.0)):
                # Sin la línea, el pico de antes de la pared del fondo es de señales
                # (n3 s24: δ=-87 a dF=200 y cruza E/T3; la base cierra con dF=97).
                if not (C.ROUTE_FIX_EARLY_STABLE_TOF and ack_est == "S" and tc == 0
                        and self._early_stable_tof(delta)):
                    delta = None
            sn = getattr(C, "ROUTE_FIX_STABLE_INFORM", None)
            if (delta is None and sn is not None and self._fix_hist
                    and len(self._line_d) < int(getattr(C, "ROUTE_FIX_LINE_MIN", 3))):
                # Gemelo A8 12-03: pico quieto en -206 (masa 0.77) desde 3.4 s sin línea ni pared al frente; fijaba al
                # final de la recta (5.3 s) y E/T1 verde confirmada tarde ya no cabía por dentro.
                n_now, pk_now, _m = self._fix_hist[-1]
                win = float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)); mmin = float(getattr(C, "ROUTE_FIX_STABLE_MASS", 0.75))
                n0 = n_now
                for n_i, pk_i, m_i in reversed(self._fix_hist):
                    if abs(pk_i - pk_now) > win or m_i < mmin:
                        break
                    n0 = n_i
                if n_now - n0 >= int(sn):
                    delta = pk_now
            if (delta is None and d_f is not None and d_f <= 100.0 and len(self._line_d) >= 8
                    and float(np.max(self._line_d) - np.min(self._line_d)) <= 40.0
                    and self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))[1] < 0.5
                    and self._line_ok(self._line_median())
                    and not self._cw_line_overshoot(dm, self._line_median())):
                # Recta corta: dF ya < 100 y el sonar sigue plano, así que el tope 105
                # se come el tramo (n3 s23). Si el pico ya pesa, se espera al sonar
                # (n3 s24: la línea a n=8 iba 32 mm corrida).
                delta = self._line_median()
            edge = getattr(C, "ROUTE_FIX_EDGE_MM", None)
            if (delta is not None and edge is not None and len(self._line_d) < int(getattr(C, "ROUTE_FIX_LINE_MIN", 3))
                    and (delta - (PARK_W_MIN - self.fix.w0_guess) < float(edge)
                         or (PARK_W_MAX - self.fix.w0_guess) - delta < float(edge))):
                # Pico pegado al extremo del rango y sin la línea: una señal en la pared supuesta (s894: -691, verdad -299).
                delta = None
            # orillas/gemelo con odometría de salida pasada: el arranque llegaba al chocar con la 1a señal. N votos azules
            # seguidos y apretados (cinta = punto fijo; la pose aún casi sin pasarse) fijan el arranque ya; _post_blue absorbe el resto.
            en = int(getattr(C, "ROUTE_FIX_BLUE_EARLY_N", 0) or 0)
            if delta is None and en > 0 and len(self._line_d) >= en and all(s == "azul" for s in self._line_vote_src[-en:]):
                last = self._line_d[-en:]
                if max(last) - min(last) <= float(getattr(C, "ROUTE_FIX_BLUE_EARLY_SPAN_MM", 30.0)) and self._line_ok(float(np.median(last))):
                    delta = float(np.median(last))
            if (delta is None and C.ROUTE_FIX_EARLY_GEOMETRIC_LINE and ack_est == "S" and tc == 0
                    and self._line_vote_src[-3:] == ["linea"] * 3
                    and max(self._line_d[-3:]) - min(self._line_d[-3:]) <= SIGN_MM / 2):
                candidate = self._stable_line_delta(dm, 3)
                if (candidate is not None
                        and PARK_W_MIN <= self.fix.w0_guess + candidate <= PARK_W_MAX):
                    delta = candidate
            n_dec = getattr(C, "ROUTE_FIX_LINE_DECIDE_N", None)
            if (delta is None and n_dec is not None and getattr(C, "ROUTE_FIX_LINE", None)
                    and len(self._line_d) >= int(n_dec)):
                delta = self._stable_line_delta(dm, int(n_dec))
            seat_delta = None
            if (delta is None and getattr(C, "ROUTE_FIX_UNIQUE_PREFIX_SEAT", False)
                    and dm.direction == "CCW" and ack_est == "S" and tc == 0
                    and self._pix_blind_heading_ok(pose, 25.0)):
                seat_delta = self._unique_prefix_seat_delta(dm, pose)
                delta = seat_delta
            forced = False
            if delta is None and self._past_straight(dm, pose) and not self._force_wait(pose, dm):
                # Sin pico al final de la recta: la media (sin lecturas que
                # decidan, el histograma queda plano cerca de lo supuesto).
                delta = self.fix.mean()
                if (getattr(C, "ROUTE_FIX_LINE", None) and len(self._line_d) >= int(getattr(C, "ROUTE_FIX_LINE_MIN", 3))
                        and not self._line_ok(self._line_median())):
                    # La cinta contradice a los ToF: el pico de los ToF (corridas 100/101: cinta -565, ToF ~-150).
                    pk, pm = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
                    delta = pk if pm >= 0.2 else delta
                elif getattr(C, "ROUTE_FIX_LINE", None) and len(self._line_d) >= int(getattr(C, "ROUTE_FIX_LINE_MIN", 3)):
                    delta = self._line_median()
                    # 1-2 votos lejanos de la cinta van ~+60 mm corridos y el pico del sonar del otro lado
                    # (gemelo s9: cinta +649, pico +546 m=0.62, verdad +587; s22: +83 / -10, verdad +17).
                    blend = getattr(C, "ROUTE_FIX_FORCE_BLEND_MM", None)
                    pk, pm = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
                    if (self._force_recta_prefers_tof(delta, pk, pm)
                            or (C.ROUTE_FIX_LINE_WEIGH_TOF
                                and self._line_vote_src == ["recta"]
                                and not PARK_W_MIN <= self.fix.w0_guess + delta <= PARK_W_MAX
                                and tol is not None and abs(pk - delta) > float(tol)
                                and self._tof_has_start_peak(pm))):
                        # Un pico firme puede prevalecer ante pocos votos de recta.
                        delta = pk
                    elif (blend is not None and len(self._line_d) < 3 and pm >= 0.2
                          and abs(pk - delta) <= float(blend)):
                        delta = 0.5 * (pk + delta)
                forced = True
                cap = getattr(C, "ROUTE_FIX_FORCE_MAX_NO_LINE_MM", None)
                if (cap is not None and not self._line_d
                        and abs(float(delta)) > float(cap)):
                    delta = None
                    forced = False
                # Sin cinta y con el histograma plano la media es el centro del rango (n2 s36: -158, verdad -319):
                # esperar evidencia un rato (el carro avanza lento, ver ROUTE_FIX_PENDING_CREEP_PWM).
                pend = getattr(C, "ROUTE_FIX_PENDING_FRAMES", None)
                pk, pm = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
                edge = float(getattr(C, "ROUTE_FIX_EDGE_MM", None) or 30.0)
                # pico pegado a un extremo del rango = señal en la pared supuesta (n2 s36: +21 con masa 0.57, verdad -319)
                flat = (pm < float(getattr(C, "ROUTE_FIX_PENDING_MASS", 0.1))
                        or pk - (PARK_W_MIN - self.fix.w0_guess) < edge or (PARK_W_MAX - self.fix.w0_guess) - pk < edge)
                if pend is not None and not self._line_d and flat and self._pend_n < int(pend):
                    self._pend_n += 1
                    delta = None
            if delta is not None:
                if C.ROUTE_FIX_PILLAR_PAIR and len(self._line_d) >= 3:
                    p_shift = 3 * SIGN_MM
                    if getattr(C, "ROUTE_FIX_LINE_VOTE_REJECT", False):
                        if self._recta_vote_span() >= float(getattr(C, "ROUTE_FIX_LINE_RECTA_DRIFT_MM", 40.0)):
                            p_shift = SIGN_MM
                    delta = self._pillar_pair_delta(dm, delta, p_shift)
                # El pie proyectado del pilar adelanta ligeramente el avance
                # estimado en CCW. Compensa el sesgo de la madera por separado.
                park_bias = 15.0 if seat_delta is not None else 0.0
                cmarg = getattr(C, "ROUTE_FIX_CAM_SEAT_MARGIN", None)
                if cmarg is not None and len(self._line_d) < 3:   # 662/663: con 5-7 votos de cinta (-178) las latas lo mandaban a +685
                    # Validador: las latas ya vistas deben caer en asientos legales. Si cámara+ToF prefieren otro δ
                    # por >= cmarg (log) y a >100 mm, ese manda (gemelo 12-01, 1517 semillas: 8/28 arranques malos
                    # corregidos, 0 empeorados; adelantar el arranque con esto daba 5 errores de ~400 mm, descartado).
                    ll, ncl = self._cam_seat_ll(dm)
                    if ll is not None and ncl >= 2:
                        D = self.fix.deltas
                        comb = self.fix.logp + ll
                        ib = int(np.argmax(comb))
                        far = np.abs(D - D[ib]) > 100.0
                        if (far.any() and comb[ib] - comb[far].max() >= float(cmarg)
                                and abs(float(D[ib]) - float(delta)) > 100.0):
                            print(f"[ROUTE] arranque por latas en asientos: {float(delta):+.0f} -> {float(D[ib]):+.0f} mm "
                                  f"(margen {float(comb[ib] - comb[far].max()):.1f}, {ncl} latas)", flush=True)
                            delta = float(D[ib])
                self._fix_n_votes = len(self._line_d) if forced else 99
                pose = self._apply_fix(dm, ack, delta, forced, park_bias=park_bias)
                conf, empty = self._resolved(dm)
        elif (getattr(C, "ROUTE_FIX_BLUE", False) and not self._post_blue_done
              and tc is not None and tc <= 0):
            self._post_blue(dm, ack, pose)
            pose = self.loc.pose()
        if C.ROUTE_PARK_REFINE and self.fixed and tc is not None and tc <= 11:
            if self._park_refine is None:
                self._park_refine = ParkRefine(dm.parking, dm.direction, self.park_w)
            new_return = (_ack_est(ack) in ("S", "C", "R")
                          and self._park_refine.update(tc, ack, pose, self.loc))
            # Use third-pass returns while the ESP is still following the
            # route at tc=11. The firmware may start parking during this turn.
            if tc == 11 and (new_return or self._park_refined_w is None):
                result = self._park_refine.estimate()
                # The prior's p90 was about 43 mm. Only act on large disagreements.
                if result is None or abs(result[0] - self.park_w) < 70:
                    result = (self.park_w, 0)
                if result[0] != self._park_refined_w:
                    self._park_refined_w, passes = result
                    print(f"[PARKREF] w0={self._park_refined_w:.0f} p0={self.park_w:.0f} "
                          f"passes={passes} tc={tc:.0f}", flush=True)
        if C.ROUTE_PARK_OBS_PRIOR and self.fixed and tc is not None and 3 <= tc <= 12:
            self._observe_park_prior(dm, tc, ack, pose, self.loc.odom)
        if lap1 and self.fixed:
            self._update_views(conf, empty, pose)
            conf, empty = self._resolved(dm)
        if lap1 and self._seat_roi(conf, empty, pose):
            conf, empty = self._resolved(dm)
        unknown = [k for k in self._all_seats() if k not in conf and k not in empty]
        self._track_late_conf(conf, pose, lap1, dm.parking)
        # Color provisional: el mapa confirma ya cerca (la detección tiene que
        # caer a <=160 mm del asiento); los votos de color llegan antes. Con
        # >=2 votos y ventaja, la ruta ya toma el lado de ese color (semilla 87:
        # rojo confirmado a 585 mm, la ruta lo rodeaba por el lado malo).
        # Sin votos, el color de la ROI de la columna (ROUTE_SEAT_ROI); los votos ganan.
        prov = {}
        roi_seats = set()
        nmin = int(getattr(C, "ROUTE_PROVISIONAL_VOTES", 2))
        for k in unknown:
            v = getattr(dm, "_votes", {}).get(k)
            if v:
                for col, oth in (("Red", "Green"), ("Green", "Red")):
                    if v.get(col, 0) >= nmin and v.get(col, 0) >= v.get(oth, 0) + 1:
                        prov[k] = col
            rc = self.roi_color.get((k[0], _COL[k[1]]))
            if rc is not None:
                roi_seats.add(k)
                prov.setdefault(k, rc)
            if k not in prov and self._prov1_ok(k, v, pose, dm.direction):
                prov[k] = "Red" if v.get("Red", 0) else "Green"
                if k not in self.__dict__.setdefault("_prov1_seen", set()):
                    self._prov1_seen.add(k)
                    print(f"[ROUTE] {k[0]}/{k[1]} {prov[k]} provisional con 1 voto (tc<4)", flush=True)
        plan_seats = {**conf, **prov}
        plan_unknown = [k for k in unknown if k not in prov]
        if getattr(C, "ROUTE_PROV_RULES", False) and prov:
            rule = self._rule_empty(plan_seats)
            plan_unknown = [k for k in plan_unknown if k not in rule]
        # Medio vista: la fila (exterior/interior, 200 mm) es lo que la visión confunde (N/T3<->N/T1,
        # S/T4<->S/T2, E/X1<->E/X2), la columna no. Las filas posibles salen de dónde cayeron las
        # detecciones (mediana lateral, DigitalMap.row_candidates): cerca de una fila, solo esa; entre
        # las dos, se esquivan ambas con el mismo color (por regla la otra está vacía: nunca dos en la
        # misma columna). Las reglas de la recta, contadas con una sola señal, descartan la X de en
        # medio. Nada de eso frena: la ruta ya pasa por el lado bueno sea cual sea la fila.
        half_seats = set()
        if getattr(C, "ROUTE_HALF_SEEN", False) and prov:
            ghosts, half_seats = self._half_seen(dm, conf, empty, prov, roi_seats)
            plan_seats = {**plan_seats, **ghosts}
            plan_unknown = [k for k in plan_unknown if k not in half_seats]
        frozen_only = {}
        if getattr(C, "ROUTE_MAP_FREEZE", False):
            # Vueltas 2-3 (tc >= 4): lo que ya tenía color (confirmado, provisional o fantasma de fila) no vuelve a vacío ni
            # a desconocido para el planificador; solo cambia de color si el mapa actual lo dice. Un solo punto: da igual por qué se vació.
            tcn = max(float(getattr(self, "_tc_max", 0) or 0), float(_ack_num(ack or "", "tc") or 0))
            # Desde ROUTE_MAP_FREEZE_TC (con el cajón ya ubicado). orillas135/137: medio segundo antes de la esquina 1 el
            # rojo provisional de S/T1 bajó de votos, la ruta lo soltó y planeó encima; al volver ya no daba para rodearlo.
            if tcn >= float(getattr(C, "ROUTE_MAP_FREEZE_TC", 4)) and self.fixed:
                fz = self.__dict__.setdefault("_map_freeze", {})
                for k, col in plan_seats.items():
                    fz[k] = col
                frozen_only = {k: col for k, col in fz.items() if k not in plan_seats and (k[0] != dm.parking or getattr(C, "ROUTE_MAP_FREEZE_PARK", False))}
                if frozen_only:
                    plan_seats = {**plan_seats, **frozen_only}
                    plan_unknown = [k for k in plan_unknown if k not in frozen_only]
        if getattr(C, "ROUTE_X_SOLA", False):
            # orillas961/962 (CW): S/X2G de un voto débil a 1.8 m quedó congelada hasta la vuelta 3; con S/T2G y S/T3R
            # confirmadas la ruta la rodeaba por fuera y luego se metía por dentro de S/T3R a 50 cm: la rozaba.
            drop = _x_sola(plan_seats, conf)
            for k in drop:
                plan_seats.pop(k)
                self.__dict__.get("_map_freeze", {}).pop(k, None)
            if drop and drop != getattr(self, "_x_sola_prev", None):
                print("[ROUTE] X sin confirmar con otra señal en su recta, fuera: " + " ".join(f"{s}/{o}" for s, o in sorted(drop)), flush=True)
            self._x_sola_prev = drop
        if getattr(C, "ROUTE_COLUMN_CONFLICT", False):
            # Por regla nunca hay dos señales en la misma columna (T2/T4, T1/T3, X1/X2). Un provisional o fantasma
            # que contradice a la confirmada de su columna toma el color de la confirmada (run 182: S/T2 Green
            # provisional + S/T4 Red confirmado -> plan infactible con isla=37 y el carro chocó con la isla).
            twin_of = {"T1": "T3", "T3": "T1", "T2": "T4", "T4": "T2", "X1": "X2", "X2": "X1"}
            fixd = {}
            for (sec, seat), col in plan_seats.items():
                if (sec, seat) in conf or seat not in twin_of:
                    continue
                cc = conf.get((sec, twin_of[seat]))
                if cc is not None and cc != col:
                    fixd[(sec, seat)] = cc
            if fixd:
                if fixd != getattr(self, "_col_fix_prev", None):
                    print("[ROUTE] columna contradice a la confirmada: " + " ".join(f"{s}/{o}->{c}" for (s, o), c in sorted(fixd.items())), flush=True)
                plan_seats = {**plan_seats, **fixd}
            self._col_fix_prev = fixd
        self._ghost_fb = None
        gtc = getattr(C, "ROUTE_CONF_GHOST_TC", None)
        if gtc is not None and float(getattr(self, "_tc_max", 0) or 0) < float(gtc) and getattr(dm, "row_candidates", None):
            # Vuelta 1: una señal confirmada con la pose aún corrida (W/T1 por W/T3, s35) puede estar en la otra fila de su
            # columna; si la mediana lateral observada también cae cerca de ella, la ruta esquiva las dos con el mismo color.
            ghosts2 = {}
            for (sec, seat), col in conf.items():
                for other in dm.row_candidates(sec, seat, col, float(getattr(C, "ROUTE_CONF_GHOST_TOL_MM", 150.0))):
                    tw = (sec, other)
                    if other != seat and tw not in conf and tw not in plan_seats:
                        ghosts2[tw] = col
            hold_mm = getattr(C, "ROUTE_GHOST_HOLD_MM", None)
            if (hold_mm is not None and self.fixed
                    and float(getattr(self, "_tc_max", 0) or 0) >= float(getattr(C, "ROUTE_GHOST_HOLD_TC", 4))):
                # Cerca del carro el fantasma de fila no entra ni sale (run 180: N/X1R parpadeó 4 veces en 0.4 s
                # a media recta; cada replan subía la ruta con tope de PWM y el volantazo frenando corrió la pose).
                prev = getattr(self, "_ghost2_prev", {})
                def _near(k):
                    sx, sy = section_to_world(k[0], *SEATS[k[1]])
                    return math.hypot(sx - pose[0], sy - pose[1]) < float(hold_mm)
                g = {k: c for k, c in ghosts2.items() if k in prev or not _near(k)}
                g.update({k: c for k, c in prev.items()
                          if k not in g and k not in conf and k not in plan_seats and _near(k)})
                if set(g) != set(ghosts2):
                    print(f"[ROUTE] fantasma retenido cerca: " + " ".join(f"{s}/{o}" for s, o in sorted(set(g) ^ set(ghosts2))), flush=True)
                ghosts2 = g
            self._ghost2_prev = dict(ghosts2)
            if ghosts2:
                self._ghost_fb = ({k: v for k, v in plan_seats.items()}, list(plan_unknown))   # sin fantasmas, por si el plan sale infactible
                half_seats |= set(ghosts2)
                plan_seats = {**plan_seats, **ghosts2}
                plan_unknown = [k for k in plan_unknown if k not in ghosts2]
        ctc = getattr(C, "ROUTE_COL_GHOST_TC", None)
        if ctc is not None and float(getattr(self, "_tc_max", 0) or 0) < float(ctc) and getattr(dm, "stray_seats", None):
            # Detecciones que ninguna señal conocida explica (orillas110/111: el verde solo de E/X1 visto entrando
            # a la esquina caía entre T2 y X1, visto en la recta caía en T1; ganó T1, la carta vació X1 y la ruta le
            # pasó encima en la vuelta 2): los asientos de su fila cerca de ese grupo se esquivan con su color.
            tol = float(getattr(C, "ROUTE_COL_GHOST_TOL_MM", 320.0))
            ghosts3 = {k: c for k, c in dm.stray_seats({**conf, **prov}, tol, float(getattr(C, "ROUTE_COL_GHOST_FAR_MM", 250.0))).items()
                       if k not in plan_seats}
            if ghosts3:
                if self._ghost_fb is None:
                    self._ghost_fb = ({k: v for k, v in plan_seats.items()}, list(plan_unknown))
                if ghosts3 != getattr(self, "_col_ghosts_prev", None):
                    print(f"[ROUTE] columna medio vista: " + " ".join(f"{s}/{o}={c[0]}" for (s, o), c in sorted(ghosts3.items())), flush=True)
                half_seats |= set(ghosts3)
                plan_seats = {**plan_seats, **ghosts3}
                plan_unknown = [k for k in plan_unknown if k not in ghosts3]
            self._col_ghosts_prev = ghosts3
        special = getattr(dm, "_special", ())
        if special:
            # orillas589: el mapa ya borró N/X1R (era el rojo de 150 en N/T3), pero votos/ROI/mapa congelado lo
            # volvían a meter y el plan final quedaba infactible (no estacionaba). La carta no deja X con otra lata.
            drop = {k for k, c in plan_seats.items() if k[1] in ("X1", "X2") and (k[0], c) in special and k not in conf}
            if drop:
                plan_seats = {k: v for k, v in plan_seats.items() if k not in drop}
                plan_unknown = [k for k in plan_unknown if k not in drop]
                for k in drop:
                    self.__dict__.get("_map_freeze", {}).pop(k, None)
                if self._ghost_fb is not None:
                    fs, fu = self._ghost_fb
                    self._ghost_fb = ({k: v for k, v in fs.items() if k not in drop}, [k for k in fu if k not in drop])
        extra, extra_key, anchor_replan = None, None, False
        if not self.fixed:
            # Recta del cajón sin el avance: sus asientos no se pueden ubicar;
            # se planea con lo que la cámara ve relativo al carro.
            plan_seats = {k: v for k, v in plan_seats.items() if k[0] != dm.parking}
            plan_unknown = [k for k in plan_unknown if k[0] != dm.parking]
            extra, extra_key = self._prefix_extras(dm, pose)
            if self._pre_key is not None and extra_key != self._pre_key:
                anchor_replan = True
            self._pre_key = extra_key

        hug = None
        tcf = _ack_num(ack or "", "tc")
        if tcf is not None:
            self._tc_max = max(getattr(self, "_tc_max", 0), tcf)   # el ack no llega en todos los cuadros: la ruta del final no se apaga
        tcf = getattr(self, "_tc_max", None)
        if (self.fixed and self.park_w is not None and tcf is not None
                and tcf >= int(getattr(C, "ROUTE_FINAL_HUG_TC", None) or getattr(C, "ROUTE_FINAL_TC", 11))
                and getattr(C, "ROUTE_FINAL_HUG", True)):
            # Final sin U: la ruta lleva al carro a la pared del cajón antes de la primera madera.
            pk = _stall_far_along(dm.parking, dm.direction, self.park_w)
            hug = (float(C.ROUTE_FINAL_D_MM), pk - 304.0 - float(C.ROUTE_FINAL_LEAD_MM),
                   pk, float(C.ROUTE_FINAL_W))
            # Tras la vuelta 3 solo el asiento de ENTRADA de la recta del cajón (T1 en CCW, T2 en CW) obliga
            # su lado; las demás dan igual por qué lado se rebasan y se planean por el de la pared, donde va el hug
            # (orillas527/528: verde W/T2 en CCW obligaba a pasar por dentro, el carro nunca llegaba a la línea de la
            # pared y el ESP hacía la U). Sin lado (solo holgura) la DP las cortaba por dentro y el carro las tocaba
            # al ir a la pared (banco reglasB: 5/48).
            entry, free = _final_box(plan_seats, dm.parking, dm.direction)
            self._final_free = free
            wall = "Red" if dm.direction == "CCW" else "Green"
            plan_seats = {k: (wall if k in free else v) for k, v in plan_seats.items()}
            room = getattr(C, "ROUTE_FINAL_HUG_SKIP_ROOM_MM", None)
            if entry is None and getattr(C, "ROUTE_FINAL_HUG_SKIP_EDGE", False) and room is not None:
                # orillas661: cajón en la orilla sin señal de entrada; la 1a madera queda a la salida de la esquina y el
                # hug llevaba al carro de frente a ella. Sin hug va a la altura de las vueltas, como con la señal (640).
                seat_in = "T2" if dm.direction == "CW" else "T1"
                first0 = (1 if dm.direction == "CW" else -1) * (SEATS[seat_in][1] - OUTER_HALF_MM)
                if pk - 304.0 - first0 < float(room):
                    hug = None
            if entry is not None:
                first, color = entry
                inside = "Red" if dm.direction == "CW" else "Green"
                if (color == wall and getattr(C, "ROUTE_FINAL_HUG_SKIP_WALLSIGN", False)
                        and (room is None or pk - 304.0 - first < float(room))):
                    # orillas640: la señal de entrada ya obliga el lado de la pared; el hug encima lo cargaba a la
                    # 1a madera. Sin hug va a la altura de las vueltas normales (donde CW sí estacionaba).
                    # Con espacio tras la señal (cajón al fondo) el hug sí cabe: sin él el carro llegaba a ext 65-73 cm y
                    # el ESP no entraba al carril (gemelo 12-01: 9 atoradas "sin entrada al carril", w0 CCW ~1050).
                    hug = None
                elif C.ROUTE_FINAL_AFTER_INSIDE and color == inside and pk - 280.0 - first >= 400.0:
                    # 280 mm reservados para detectar la madera y armar el escaneo.
                    # La DP conserva la restricción de lado y la holgura de la entrada.
                    hug = (750.0, first + 100.0, pk, 80.0)
        guard = C.ROUTE_REPLAN_STALE_MAP and self.fixed and 1 <= (tcf or 0) < 4
        previous = self.route
        loading = (guard and bool(self.upload) and self.esp_route is not None
                   and self.esp_route.report["wall_mm"] >= 220
                   and self._row_ghost_outward(self._conf_prev, conf, pose))
        key = (dm.direction, dm.parking, self.park_w, self.shift,
               tuple(sorted(plan_seats.items())), tuple(sorted(plan_unknown)), extra_key, hug,
               bool(plan_unknown) and float(getattr(self, "_tc_max", 0) or 0) < 4.0)   # ROUTE_L1_ISLAND_MM: al llegar a tc 4 replanea sin el castigo
        if getattr(C, "ROUTE_REPLAN_V2", False):
            # Mapa completo antes de tc 4: replanear al entrar a V2 con ancla nueva (gemelo ehcut: P0 -0.17/-0.13/-0.28 s, fallas =).
            key += (float(getattr(self, "_tc_max", 0) or 0) >= 4.0,)
        old = self.key
        if (getattr(C, "ROUTE_SKIP_UNKNOWN_SHRINK", False) and old is not None and self.fixed
                and self.route is not None and key != old and key[:4] == old[:4] and key[4] == old[4]
                and key[6:] == old[6:] and set(key[5]) < set(old[5])):
            # orillas738/739: plan#6, #7, #10 salían con las mismas señales; solo cambiaba que un asiento desconocido
            # se vio vacío. La ruta vigente ya lo rodeaba (más conservadora): no se recalcula ni se pasa el volante a la Pi.
            key = old
        if key != self.key and key != self._job_key and key != getattr(self, "_rejected_key", None):
            if old is not None and len(old) == len(key):
                parts = ("dir", "park", "park_w", "shift", "señales", "desconocidos", "extra", "hug")
                why = [p for p, a, b in zip(parts, old, key) if a != b]
                print(f"[ROUTE] replan por: {' '.join(why)}", flush=True)
            # Continuidad: la ruta nueva empata EXACTO con la anterior en las
            # estaciones de adelante del carro (por ahí va mientras sube al
            # ESP); el primer plan sale de la pose del carro con su rumbo. Con
            # el marco recién corregido o la señal de la recta del cajón recién
            # vista, también desde la pose (la anterior ya no sirve).
            lock = None
            anchor = (pose[0], pose[1], pose[2])
            if (self.route is not None and getattr(self.route, "d_stations", None) is not None
                    and self.route_shift == self.shift and not anchor_replan):
                k0 = RR.station_of(self.route, pose[0], pose[1])
                nst = len(self.route.d_stations)
                nl = int(getattr(C, "ROUTE_LOCK_STATIONS", 7))
                lead = getattr(C, "ROUTE_LOCK_LEAD_S", None)
                if lead is not None:
                    # El plan se adopta ~lead s despues: el prefijo fijo empieza donde estara el carro, no donde esta.
                    v = float(C.ROUTE_PROFILE_K_MM_S_PER_PWM) * ((255 if self.rv is None else self.rv) - float(C.ROUTE_PROFILE_PWM0))
                    k0 = (k0 + int(round(max(v, 0.0) * float(lead) / (self.route.length_mm / nst)))) % nst
                lock = {(k0 + j) % nst: float(self.route.d_stations[(k0 + j) % nst]) for j in range(nl)}
                anchor = None
            args = (dm.direction, plan_seats, dm.parking, plan_unknown, anchor, lock, self.park_w, extra, hug)
            stale = set()
            if guard and frozen_only:
                # Solo retirar una hipótesis congelada que contradice una
                # confirmación y ya quedó detrás. Los obstáculos por delante
                # conservan todas sus restricciones.
                hd = math.radians(pose[2])
                fx, fy = math.sin(hd), math.cos(hd)
                for sec, seat in set(frozen_only) & self._rule_empty(conf):
                    sx, sy = section_to_world(sec, *SEATS[seat])
                    if (pose[0] - sx) * fx + (pose[1] - sy) * fy > 100:
                        stale.add((sec, seat))
            plan_kwargs = {"fb": self._ghost_fb, "tc": getattr(self, "_tc_max", 0), "stale": stale}
            prov_only = [k for k in prov if k not in conf and k in plan_seats]
            if prov_only and getattr(C, "ROUTE_PROV_FALLBACK", False):
                # orillas812: S/X1G provisional (3 votos débiles: el verde de E/T1 a 1.9 m medido a 0.9-1.3 m) + S/T2R
                # confirmado = plan infactible; se descartaba y el carro siguió la ruta vieja (S/T2 verde) pasando el rojo
                # por el lado de la isla. Último intento: sin los provisionales (y sin fantasmas), que quedan como sin ver.
                base_s, base_u = self._ghost_fb if self._ghost_fb is not None else (plan_seats, plan_unknown)
                plan_kwargs["fb_prov"] = ({k: v for k, v in base_s.items() if k not in prov_only},
                                          list(base_u) + [k for k in prov_only if k not in base_u])
            if lock is not None and getattr(C, "ROUTE_LOCK_FALLBACK_ANCHOR", False):
                # orillas748: S/T2R confirmado con el carro en el carril de adentro; el lock no cabía (el carro iba del
                # lado ilegal), la DP soltó todo y la ruta salió 570 mm a un lado: el PP cruzó en diagonal frente al rojo.
                plan_kwargs["fallback"] = (pose[0], pose[1], pose[2])
            hold = anchor_replan and self.route is not None
            if getattr(C, "ROUTE_PLAN_ASYNC", False):
                # Carro real: la DP tarda ~1-2 s en la Pi; corre aparte y el
                # carro sigue la ruta anterior (lento) mientras tanto.
                if self._job is None:
                    import threading
                    self._job_key = key
                    self._job_out = None
                    self._job_shift = self.shift
                    self._job_hold = hold
                    self._job = threading.Thread(target=self._run_plan, args=args, kwargs=plan_kwargs, daemon=True)
                    self._job.start()
            elif getattr(C, "ROUTE_PLAN_DELAY_S", None) is not None and self.route is not None:
                # Twin: el plan sale ya, pero se adopta tras el retraso de la Pi (ruta anterior mientras).
                if self._delay_left is None:
                    self._job_key = key
                    route, seats, unk = self._solve_plan(*args, **plan_kwargs)
                    self._delay_plan = (route, key, dict(seats), list(unk), self.shift, hold)
                    self._delay_left = int(round(float(C.ROUTE_PLAN_DELAY_S) * float(getattr(C, "PI_FPS", 40.0))))
            else:
                route, seats, unk = self._solve_plan(*args, **plan_kwargs)
                self._adopt(route, key, seats, unk, empty, dm, self.shift, hold)
        if self._delay_left is not None:
            self._delay_left -= 1
            if self._delay_left <= 0:
                route, k, seats, unk, sh, hd_ = self._delay_plan
                self._adopt(route, k, seats, unk, empty, dm, sh, hd_)
                self._delay_left = None
                self._delay_plan = None
                self._job_key = None
        if self._job is not None and not self._job.is_alive():
            if self._job_out is not None:
                self._adopt(self._job_out, self._job_key, dict(self._job_conf), self._job_unknown, empty, dm,
                            self._job_shift, getattr(self, "_job_hold", False))
            self._job = None
            self._job_key = None
        if self.follower is None:
            return None, "", None

        x, y, hd = pose
        # La ruta de la Pi puede estar en el marco anterior (planeación en curso).
        ax, ay = self.axis
        ds = self.shift - self.route_shift
        wheel = self.follower.steer(x - ds * ax, y - ds * ay, hd)
        self.pi_wheel = wheel
        servo = wheel * float(C.SERVO_FULL_LOCK_CMD_DEG) / float(C.MAX_WHEEL_STEER_DEG)
        obs = max(-1.0, min(1.0, servo / C.PP_STEER_GAIN))
        slow = int(getattr(C, "ROUTE_SLOW_PWM", 100))
        self._rv_src = None
        self._rv_prev = None
        if self.fixed:
            # Los asientos con color por ROI ya tienen lado: no frenan (ni cuentan para la parada).
            speed_unknown = [k for k in unknown if k not in roi_seats and k not in half_seats]
            # Después de la vuelta 1 (tc >= ROUTE_UNSEEN_MAX_TC) lo que falta no frena: la ruta ya lo
            # esquiva como obstáculo (orillas48: N/T3 sin confirmar hasta la vuelta 3, PWM 130 en cada pasada).
            _max_tc = getattr(C, "ROUTE_UNSEEN_MAX_TC", None)
            _past = _max_tc is not None and float(getattr(self, "_tc_max", 0) or 0) >= float(_max_tc)
            self.rv = self._speed(speed_unknown, (x - ds * ax, y - ds * ay, hd)) if (lap1 and not _past) else None
            self._rvt("sin_ver")
            late_pwm = getattr(C, "ROUTE_LATE_CONF_PWM", None)
            late = getattr(self, "_late", None)
            if late and getattr(C, "ROUTE_LATE_CONF_RELEASE", False):
                late = [k for k in late if not self._late_clear(k)]
            if late_pwm is not None and late:
                self.rv = int(late_pwm) if self.rv is None else min(self.rv, int(late_pwm))
                self._rvt("tarde")
            self._late_dodge_update(late)
            exit_pwm = getattr(C, "ROUTE_PARK_EXIT_SIGN_PWM", None)
            if exit_pwm is not None and float(getattr(self, "_tc_max", 0) or 0) < 1:
                # orillas739-747: la señal de la recta del cajón se ve desde 0.5 s pero entra a la ruta al fijar el
                # cajón (2.2-4.0 s), ~1 s antes de pasarla; ya suelto el tope ciego el carro llegaba a 0.8-1.0 m/s
                # y la esquivaba a 47-99 mm. Tope hasta que la cámara la deja atrás.
                hr = math.radians(hd)
                fx, fy = math.sin(hr), math.cos(hr)
                cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
                cx, cy = x + fx * cam, y + fy * cam
                for (sec, seat), _col in conf.items():
                    if sec != dm.parking:
                        continue
                    sx, sy = section_to_world(sec, *SEATS[seat])
                    if (sx - cx) * fx + (sy - cy) * fy > -100.0:
                        self.rv = int(exit_pwm) if self.rv is None else min(self.rv, int(exit_pwm))
                        self._rvt("salida_cajon")
                        break
            self._far_route_cap(x, y, ack_est)
            self._corr_cap(x - ds * ax, y - ds * ay, hd, wheel, ack_est, tcf)
        else:
            # Sin el avance: lento. Con el frontal lejos de la pared del fondo
            # (dF >= 100 cm, sin eco = 200) el perfil manda; al verla, tope ciego.
            d_f = _ack_num(ack or "", "dF")
            if not (d_f is not None and d_f >= 100.0):
                blind = getattr(C, "ROUTE_BLIND_PWM", None)
                self.rv = slow if blind is None else int(blind)
                self._rvt("ciego")
            # 2026-11-09 (corrida 13:26): sin el cajón ubicado la cámara no entra al mapa y la ruta
            # cruzó por el primer verde a rv 216. Tope de salida y alto si el frontal ve algo cerca.
            pre = getattr(C, "ROUTE_PREFIX_PWM", None)
            if pre is not None:
                self.rv = int(pre) if self.rv is None else min(self.rv, int(pre))
                self._rvt("prefijo")
            stop_cm = getattr(C, "ROUTE_PREFIX_STOP_CM", None)
            if stop_cm is not None and d_f is not None and 0.0 < d_f < float(stop_cm):
                self._pre_stop += 1
                cap = 0 if self._pre_stop <= int(getattr(C, "ROUTE_PREFIX_STOP_FRAMES", 20)) else slow
                self.rv = cap if self.rv is None else min(self.rv, cap)
                self._rvt("prefijo_alto")
            elif d_f is not None and d_f > 0.0:
                self._pre_stop = 0
        if abs(self.follower.cte) > float(getattr(C, "ROUTE_CTE_SLOW_MM", 40.0)):
            # lejos de la ruta (recién replaneada o perturbado): lento hasta volver
            cte_cap = _pwm("ROUTE_CTE_PWM")
            if getattr(C, "ROUTE_CTE_URGENT_MM", None) is not None and self._cte_urgent(conf, empty):
                if not self.fixed:
                    # 110 en vez de 105 corre ~2 cm y el cajón magenta (n4 s24).
                    if getattr(C, "ROUTE_BLIND_PWM", None) is None or float(C.ROUTE_BLIND_PWM) <= 110:
                        cte_cap = min(cte_cap, int(getattr(C, "ROUTE_CTE_URGENT_PWM", 120)))
                    b = getattr(C, "ROUTE_BLIND_PWM", None)
                    cte_cap = min(cte_cap, slow if b is None else int(b))
                elif (cte_urgent_holds(self.follower.cte, *_chord_ahead(self.follower), *self._offset_body(conf))
                      or _grip_pwm(wheel) < int(C.ROUTE_PROFILE_MAX_PWM)):
                    # Soltar el 110 a tope abre el estacionamiento: sin tope, n5 s21
                    # entra 9.8 mm; con el PWM del agarre, n4 s21 queda a 3.0 mm.
                    urgent_pwm = int(getattr(C, "ROUTE_CTE_URGENT_PWM", 120))
                    recovery_pwm = self._lap3_cte_recovery_cap(tc, conf, empty, hd, wheel, urgent_pwm)
                    cte_cap = min(cte_cap, recovery_pwm)
            self.rv = cte_cap if self.rv is None else min(self.rv, cte_cap)
            self._rvt("cte")
        l0cap = getattr(C, "ROUTE_L0_CTE_PWM", None)
        if l0cap is not None and self.fixed and tc is not None and float(tc) < 1.0 and abs(self.follower.cte) > float(getattr(C, "ROUTE_L0_CTE_MM", 40.0)):
            self.rv = int(l0cap) if self.rv is None else min(self.rv, int(l0cap))   # recién ubicado el cajón (tc=0): la pose saltó y el carro vuelve a la ruta nueva lento (n6 s33)
            self._rvt("cte_l0")
        self.pi_steer = (bool(self.upload) and not self.hold
                         and bool(getattr(C, "ROUTE_UPLOAD_PI_STEER", False)) and self._upload_risky())
        self._g2_pq = None
        if (getattr(C, "ROUTE_L1_GAP2", False) and self.fixed and not self.hold and unknown
                and tc is not None and 1 <= tc < 4):
            self._g2_pq = self._gap2_points(dm, pose, ack or "")
            if self._g2_pq:
                self.pi_steer = True   # modo Q del ESP: pure pursuit hacia estos puntos en vez de la ruta
        if self.upload:
            # Mientras la ruta nueva no llega completa al ESP, lento; detenido
            # si cambió desde la pose (otro carril cerca del carro).
            # ROUTE_UPLOAD_SLOW=False: el ESP sigue la ruta anterior completa
            # (doble buffer, swap en RTE), así que solo se frena en el ALTO.
            # pi_steer: el ESP gira con la Pi, sin tope de subida (pi_steer nunca va con hold: el ALTO sigue).
            if not self.pi_steer and (self.hold or (bool(getattr(C, "ROUTE_UPLOAD_SLOW", True)) and self._upload_risky())):
                _tc = _ack_num(ack or "", "tc")
                _l1u = getattr(C, "ROUTE_L1_UPLOAD_PWM", None)
                # vuelta 1 tras la primera esquina (1<=tc<4): tope propio mientras sube la ruta. En tc=0 no:
                # la ruta recién ubicado el cajón cambia de lado (n2 s33 chocó Green E/T1 a 160). U/parking igual.
                cap = 0 if self.hold else (int(_l1u) if _l1u is not None and _tc is not None and 1 <= _tc < 4 else _pwm("ROUTE_UPLOAD_PWM"))
                ramp = getattr(C, "ROUTE_UPLOAD_RAMP_PWM", None)
                if ramp is not None and cap > 0 and self._rv_last is not None:
                    # Sin frenón: el tope baja desde el último mando a ramp PWM por cuadro (el ESP sigue la ruta vieja).
                    cap = max(cap, int(self._rv_last) - int(ramp))
                self.rv = cap if self.rv is None else min(self.rv, cap)
                self._rvt("subida")
        else:
            self.hold = False
        if getattr(C, "ROUTE_SWAP_PWM", None) is not None and self._swap_left > 0:
            # Recien cambio la ruta del ESP (RTE): el carro aun no la sigue bien (la DP/subida llegaron tarde).
            self._swap_left -= 1
            self.rv = int(C.ROUTE_SWAP_PWM) if self.rv is None else min(self.rv, int(C.ROUTE_SWAP_PWM))
            self._rvt("swap")
        if getattr(C, "ROUTE_PENDING_PWM", None) is not None and (self._delay_left is not None or self._job is not None):
            # Plan en curso (la DP tarda en la Pi): la ruta vieja puede pasar por la señal recién vista.
            cap = int(C.ROUTE_PENDING_PWM)
            self.rv = cap if self.rv is None else min(self.rv, cap)
            self._rvt("plan_pendiente")
        # Perfil por curvatura: solo baja el tope (los de arriba siguen ganando).
        # Solo la vuelta 2: la 3 queda con el κ local para llegar al cajón como la base.
        corner_sign = getattr(C, "ROUTE_L1_CORNER_SIGN", None)
        can_release = (corner_sign and corner_sign.get("planned_clearance_resolved") and self.fixed
                       and 1 <= (tcf or 0) < 4 and self.esp_route is self.route
                       and self.route.report.get("feasible") and not self.upload and self._rte_n is None
                       and not plan_unknown and self.key == key)
        corner_points = []
        self._unk_secs = {sec for sec, _seat in unknown}   # rectas con asientos sin ver (regreso tras esquive afuera)
        for sec, seat in unknown:
            xy = section_to_world(sec, *SEATS[seat])
            seat_key = (sec, seat)
            if can_release and seat_key in prov and self._conf_prev.get(seat_key) == prov[seat_key]:
                # El plan activo ya respeta el color provisional. Conservar el
                # freno si el error de seguimiento puede consumir su holgura.
                r = self.route
                gap = RR._rect_dist_pose(*xy, r.x, r.y, np.radians(r.heading_deg)).min()
                reserve = float(C.ROUTE_CORNER_EXIT_CLEAR_MM) + abs(self.follower.cte)
                if gap > SIGN_MM / math.sqrt(2.0) + reserve:
                    continue
            corner_points.append(xy)
        self._unk_pts = np.asarray(corner_points, dtype=float).reshape(-1, 2)
        prof = self._profile_pwm(
            self._sign_xy(conf, empty),
            lap2=tc is not None and 4 <= tc < int(getattr(C, "ROUTE_LAP2_PROFILE_TC_MAX", 8)),
            l23=tc is not None and 4 <= tc < 12,
            l1=tc is not None and 1 <= tc < 4,
            conf=conf,
            parking=dm.parking,
        )
        if prof is not None and tc == 4 and self._l23_entry_cap and getattr(C, "ROUTE_L23_ENTRY_PWM", None) is not None:
            prof = min(prof, int(C.ROUTE_L23_ENTRY_PWM))   # primer tramo de la vuelta 2 (tc=4): el carro aún llega desviado de la vuelta 1
        if prof is not None:
            self.rv = prof if self.rv is None else min(self.rv, prof)
            self._rvt("perfil")
        if tcf is not None and tcf >= int(getattr(C, "ROUTE_FINAL_TC", 11)) and self.fixed:
            entry_seat, entry_color = ("T1", "Green") if dm.direction == "CCW" else ("T2", "Red")
            if conf.get((dm.parking, entry_seat)) == entry_color:
                sx, sy = section_to_world(dm.parking, *SEATS[entry_seat])
                section = RR._sec(dm.parking, dm.direction)
                ahead = (sx - x) * section.f[0] + (sy - y) * section.f[1]
                # El perfil de vueltas ya no manda al entrar al cajón.
                # Frenar antes del ápice y mantener el tope hasta liberar la lata.
                if -C.ROBOT_LENGTH_MM <= ahead <= 500.0 and math.hypot(sx - x, sy - y) <= 600.0:
                    cap_e = int(getattr(C, "ROUTE_PARK_ENTRY_PWM", 125))
                    self.rv = cap_e if self.rv is None else min(self.rv, cap_e)
                    self._rvt("entrada_cajon")
        # ToF interior (isla): el perfil mira la ruta, no el cte. orillas219 iba a PWM 255
        # con dL=15 cm y rozó a 9 cm. Capar por el lateral del lado de la isla.
        tof_cm = getattr(C, "ROUTE_ISLAND_TOF_CM", None)
        if tof_cm is not None and ack and dm.direction in ("CCW", "CW"):
            d_int = _ack_num(ack, "dL" if dm.direction == "CCW" else "dR")
            plan_m = getattr(C, "ROUTE_ISLAND_TOF_PLAN_MARGIN_MM", None)
            if (plan_m is not None and d_int is not None and self.follower is not None
                    and 10.0 * d_int >= self._plan_island_gap() - float(plan_m)):
                d_int = None   # el ToF ve lo que la ruta ya planeó: el cap solo vale si el carro está más cerca que el plan
            if d_int is not None and 0.0 < d_int < float(tof_cm):
                near = float(getattr(C, "ROUTE_ISLAND_TOF_NEAR_CM", 10.0))
                lo = int(getattr(C, "ROUTE_ISLAND_TOF_PWM", 120))
                span = max(float(tof_cm) - near, 1.0)
                t = min(max((float(d_int) - near) / span, 0.0), 1.0)
                cap = int(round(lo + t * (255 - lo)))
                self.rv = cap if self.rv is None else min(int(self.rv), cap)
                self._rvt("tof_isla")
        # ToF exterior (pared): bajo WALL_PANIC_CM=18 del ESP el empujón fijo pelea con la ruta y zigzaguea;
        # orillas637 vuelta 3 a PWM 255 con dL 5-11 cm rebotó contra el rojo alto de N/T3. Frenar ahí.
        wcm = getattr(C, "ROUTE_WALL_TOF_CM", None)
        if wcm is not None and ack and dm.direction in ("CCW", "CW"):
            d_ext = _ack_num(ack, "dR" if dm.direction == "CCW" else "dL")
            ahead = getattr(C, "ROUTE_WALL_TOF_SIGN_MM", None)
            if ahead is not None and d_ext is not None:
                # Solo con señal por delante (0..ahead mm, ±400 de lado): en recta libre rozar la pared no cuesta.
                sx = self._sign_xy(conf, empty) - np.array(pose[:2], dtype=float)
                h = math.radians(pose[2])
                fwd = sx[:, 0] * math.cos(h) + sx[:, 1] * math.sin(h)
                lat = -sx[:, 0] * math.sin(h) + sx[:, 1] * math.cos(h)
                if not np.any((fwd > 0) & (fwd < float(ahead)) & (np.abs(lat) < 400.0)):
                    d_ext = None
            if d_ext is not None and 0.0 < d_ext < float(wcm):
                near = float(getattr(C, "ROUTE_WALL_TOF_NEAR_CM", 10.0))
                lo = int(getattr(C, "ROUTE_WALL_TOF_PWM", 150))
                t = min(max((float(d_ext) - near) / max(float(wcm) - near, 1.0), 0.0), 1.0)
                cap = int(round(lo + t * (255 - lo)))
                self.rv = cap if self.rv is None else min(int(self.rv), cap)
                self._rvt("tof_pared")
        ehd = getattr(C, "ROUTE_EH_SLOW_DEG", None)
        if ehd is not None and tc is not None and 1 <= tc < 11 and self.follower.route is not None:
            # Rumbo muy fuera de la ruta: el volante corrige a tope y a pw alto el arco patina y se pasa (671/672).
            eh = (hd - self.follower.route.heading_deg[max(self.follower.i, 0)] + 180.0) % 360.0 - 180.0
            if abs(eh) > float(ehd):
                cap = int(C.ROUTE_EH_PWM)
                self.rv = cap if self.rv is None else min(int(self.rv), cap)
                self._rvt("rumbo")
        if guard:
            self._cap_interrupted_upload(previous, loading, _ack_num(ack or "", "od"), slow)
        fpw = getattr(C, "ROUTE_FINAL_PWM", None)
        if fpw is not None and tc is not None and tc >= int(getattr(C, "ROUTE_FINAL_TC", 11)) and self.fixed:
            self.rv = int(fpw) if self.rv is None else min(self.rv, int(fpw))   # última recta hacia el cajón: tope propio (con el perfil pursuit hasta tc 12 llegaba rápido y chocaba el cajón)
            self._rvt("final")
        npw = getattr(C, "ROUTE_PARK_NEAR_PWM", None)
        pka = getattr(self, "pka", None)
        if (npw is not None and tc is not None and tc >= 11 and self.fixed and pka is not None
                and pka < float(getattr(C, "ROUTE_PARK_NEAR_PKA_MAX", 100.0)) and self.park_w is not None):
            # Cajón a la salida de la última esquina (orillas384-390): salía a pw ~190 chueco y el escaneo no se armaba.
            from .wro_field import _barrier_corners
            pw_ = self.park_w if self._park_refined_w is None else self._park_refined_w
            d = min(math.hypot(px - x, py - y) for b in _barrier_corners(dm.parking, pw_) for px, py in b)
            if d < float(getattr(C, "ROUTE_PARK_NEAR_MM", 900.0)):
                self.rv = int(npw) if self.rv is None else min(self.rv, int(npw))
                self._rvt("cajon_cerca")
        if self._prueba_cajon and self.fixed:
            # Prueba de salida (archivo ROUTE_PRUEBA_CAJON_FILE en la Pi): ubicado el
            # cajón se para y reporta la pose cada ~1 s, para medirla con cinta.
            self.rv = 0
            self._rvt("prueba")
            self._prueba_n += 1
            if self._prueba_n % 15 == 1:
                print(f"[PRUEBA] parado: pose x={x:.0f} y={y:.0f} rumbo={hd:.1f}  cajón w0={self.park_w:.0f}  "
                      f"dL={_ack_num(ack or '', 'dL')} dR={_ack_num(ack or '', 'dR')} dF={_ack_num(ack or '', 'dF')}",
                      flush=True)
        cr = getattr(C, "ROUTE_FIX_PENDING_CREEP_PWM", None)
        if cr is not None and not self.fixed and self._pend_n > 0 and self.rv is not None and self.rv < int(cr):
            d_f = _ack_num(ack or "", "dF")
            if d_f is None or d_f <= 0.0 or d_f >= float(getattr(C, "ROUTE_PREFIX_STOP_CM", 40.0)):
                self.rv = int(cr)   # parado sin evidencia del cajón: avanza lento hasta ver la cinta
                self._rvt("creep")
        self._rv_account(tcf)
        self.dbg = (round(x), round(y), round(hd, 1), round(wheel, 1), round(self.follower.cte),
                    self.follower.i, self.rv, len(unknown))
        # ¿El ESP aceptó la última ruta? Su ACK trae rn = puntos de la ruta activa. Si tras
        # ROUTE_UPLOAD_RETRY_FRAMES no cuadra con el RTE mandado, una línea se perdió en el UART
        # y el ESP sigue con la ruta vieja: se reenvía completa.
        retry = int(getattr(C, "ROUTE_UPLOAD_RETRY_FRAMES", 0) or 0)
        if retry > 0 and self._rte_n is not None and not self.upload:
            rn = _ack_num(ack or "", "rn")
            if rn is not None and int(rn) == self._rte_n:
                self._rte_n = None
            else:
                self._rte_wait += 1
                if self._rte_wait >= retry and self._upload_full:
                    self.n_retries += 1
                    print(f"[ROUTE] reenvío #{self.n_retries}: el ESP no confirmó la ruta "
                          f"(rn={rn} esperado {self._rte_n})", flush=True)
                    self.upload = list(self._upload_full)
                    self._rte_n = None
        lines = []
        if self.upload and getattr(C, "ROUTE_ON_ESP", False):
            # shortcut: >1 línea por frame pide subir el baud (a 115200 solo cabe una junto al V2).
            _nl = getattr(C, "ROUTE_UPLOAD_LINES", 1)
            _l1n = getattr(C, "ROUTE_L1_UPLOAD_LINES", None)   # vuelta 1 (tc<4): subida entera en menos cuadros
            if _l1n is not None and getattr(self, "_tc_max", 0) < 4:
                _nl = _l1n
            for _ in range(max(1, int(_nl))):
                if not self.upload:
                    break
                lines.append(self.upload.pop(0))
                if lines[-1].startswith("RTE,"):
                    self._rte_n = int(lines[-1].split(",")[1])
                    self._rte_wait = 0
        if any(l.startswith("RTE") for l in lines):
            sd = getattr(C, "ROUTE_SWAP_DIFF_MM", None)   # solo si la ruta nueva se aparta de la del ESP en el tramo de adelante
            self._swap_left = int(getattr(C, "ROUTE_SWAP_FRAMES", 0)) if sd is None or self._upload_risky(float(sd)) else 0
            if getattr(C, "ROUTE_SWAP_NEW_ONLY", False) and not getattr(self, "_new_sign", True):
                self._swap_left = 0
            self.esp_shift = self.upload_shift
            self.esp_route = self.route
        line = "\n".join(lines) if lines else None
        if self.fixed and self.park_w is not None:
            park_w = self.park_w if self._park_refined_w is None else self._park_refined_w
            self.pka = _stall_far_along(dm.parking, dm.direction, park_w)
            if self._park_vision is not None and tc is not None and tc >= 3:
                mask = getattr(self, "park_mask", None)
                self._park_vision.update(mask, self.bev, dm.parking, dm.direction, pose, self.pka)
            if self._park_landmark is not None and tc is not None and tc >= 11:
                self._park_landmark_delta = self._park_landmark.update(
                    getattr(self, "park_feet", ()), conf, dm.parking, dm.direction, pose)
            self.pge = _park_geom_flag(dm, getattr(self, "_tc_max", 0), pose, self.pka)
            self.pgf = _park_far_signal_along(dm)
            self.pgn = _park_far_blocking_along(dm, getattr(self, "_final_free", ()))
        suffix = self._suffix() if getattr(C, "ROUTE_ON_ESP", False) else ""
        return obs, suffix, line

    def _upload_risky(self, tol=None) -> bool:
        """Mientras sube la ruta: ¿la nueva se aparta de la del ESP en el tramo de adelante?

        Sin ROUTE_UPLOAD_DIFF_MM, sin ruta previa en el ESP o en otro marco (arranque
        ciego), siempre True (frenar, como antes).
        """
        tol = getattr(C, "ROUTE_UPLOAD_DIFF_MM", None) if tol is None else tol
        old = self.esp_route
        if tol is None or old is None or self.esp_shift != self.upload_shift:
            return True
        r = self.follower.route
        n = len(r.x)
        m = int(float(getattr(C, "ROUTE_UPLOAD_HORIZON_MM", 700.0)) / (r.length_mm / n)) + 1
        j = (max(self.follower.i, 0) + np.arange(m)) % n
        d = np.hypot(r.x[j, None] - old.x[None, :], r.y[j, None] - old.y[None, :]).min(axis=1)
        return bool(d.max() > float(tol))

    def _cte_urgent(self, conf, empty) -> bool:
        """El carro, corrido |cte| de la ruta, va hacia la isla, una señal o la pared.

        Se corre la ruta de adelante (ROUTE_CTE_HORIZON_MM) el mismo cte hacia el
        lado del carro y se mide la holgura a la isla, a las señales posibles y a la
        pared. Urgente si en algún punto queda bajo ROUTE_CTE_URGENT_MM y más cerca
        (20 mm o más) que la ruta sin correr.
        """
        r = self.follower.route
        n = len(r.kappa)
        i = max(self.follower.i, 0)
        step = r.length_mm / n
        m = int(float(getattr(C, "ROUTE_CTE_HORIZON_MM", 600.0)) / step) + 1
        j = (i + np.arange(m)) % n
        h = np.radians(r.heading_deg[j])
        # Derecha de la ruta: (cos h, -sin h); cte > 0 = carro a la derecha.
        rx, ry = np.cos(h), -np.sin(h)
        cte = float(self.follower.cte)
        signs = self._sign_xy(conf, empty)

        def clearance(px, py):
            ih = float(INNER_HALF_MM)
            isl = np.hypot(np.maximum(np.abs(px) - ih, 0.0), np.maximum(np.abs(py) - ih, 0.0))
            wall = float(OUTER_HALF_MM) - np.maximum(np.abs(px), np.abs(py))
            c = np.minimum(isl, wall)
            if len(signs):
                ds = np.hypot(px[:, None] - signs[None, :, 0], py[:, None] - signs[None, :, 1]).min(axis=1)
                c = np.minimum(c, ds - 25.0)
            return c

        c0 = clearance(r.x[j], r.y[j])
        c1 = clearance(r.x[j] + cte * rx, r.y[j] + cte * ry)
        lim = float(C.ROUTE_CTE_URGENT_MM)
        return bool(np.any((c1 < lim) & (c1 < c0 - 20.0)))

    def _lap3_cte_recovery_cap(self, tc, conf, empty, heading, wheel, urgent_pwm) -> int:
        if (tc is None or not 8 <= tc < 11 or not self.route.report.get("feasible")
                or self.upload or self._rte_n is not None or self._job is not None
                or self._delay_left is not None or self.route_shift != self.shift):
            return urgent_pwm
        route_heading = self.follower.route.heading_deg[max(self.follower.i, 0)]
        heading_error = (heading - route_heading + 180.0) % 360.0 - 180.0
        cte = self.follower.cte
        # Solo liberar con corrección activa: el volante casi recto no confirma el retorno.
        if not 0.0 < abs(heading_error) < 25.0 or cte * heading_error >= 0.0 or cte * wheel >= 0.0 or abs(wheel) < 3.0:
            return urgent_pwm
        grip_pwm = _grip_pwm(wheel)
        if grip_pwm <= urgent_pwm:
            return urgent_pwm
        clearance = min(self._offset_body(conf, empty=empty))
        reserve = 40.0
        available = max(0.0, min((clearance - reserve) / abs(cte), 1.0))
        return urgent_pwm + int(available * (grip_pwm - urgent_pwm))

    def _plan_island_gap(self) -> float:
        """Holgura de la huella a la isla sobre la ruta planeada (sin cte), horizonte ROUTE_CTE_HORIZON_MM."""
        r = self.follower.route
        n = len(r.kappa)
        i = max(self.follower.i, 0)
        m = int(float(getattr(C, "ROUTE_CTE_HORIZON_MM", 600.0)) / (r.length_mm / n)) + 1
        j = (i + np.arange(m)) % n
        ih = float(INNER_HALF_MM)
        g = 1e9
        for cx, cy in RR._corners_pose(r.x[j], r.y[j], np.radians(r.heading_deg[j])):
            g = min(g, float(np.hypot(np.maximum(np.abs(cx) - ih, 0.0), np.maximum(np.abs(cy) - ih, 0.0)).min()))
        return g

    def _offset_body(self, conf, *, empty=None) -> tuple[float, float, float]:
        """Holgura de la huella (pared, lata confirmada, isla), corrida el cte y sobre la ruta."""
        r = self.follower.route
        n = len(r.kappa)
        i = max(self.follower.i, 0)
        step = r.length_mm / n
        m = int(float(getattr(C, "ROUTE_CTE_HORIZON_MM", 600.0)) / step) + 1
        j = (i + np.arange(m)) % n
        h = np.radians(r.heading_deg[j])
        cte = float(self.follower.cte)
        rx, ry = np.cos(h), -np.sin(h)
        px = r.x[j] + cte * rx
        py = r.y[j] + cte * ry
        wall = island = 1e9
        ih = float(INNER_HALF_MM)
        for pts in (RR._corners_pose(px, py, h), RR._corners_pose(r.x[j], r.y[j], h)):
            for cx, cy in pts:
                wall = min(wall, float(OUTER_HALF_MM - np.maximum(np.abs(cx), np.abs(cy)).max()))
                isl = np.hypot(np.maximum(np.abs(cx) - ih, 0.0), np.maximum(np.abs(cy) - ih, 0.0))
                island = min(island, float(isl.min()))
        if empty is None:
            signs = np.asarray(
                [section_to_world(sec, *SEATS[seat]) for sec, seat in conf], dtype=float).reshape(-1, 2)
        else:
            signs = self._sign_xy(conf, empty)
        if len(signs) == 0:
            sign = 1e9
        else:
            gap = RR._rect_dist_pose(signs[:, 0], signs[:, 1], px, py, h) - SIGN_MM * 0.5 * math.sqrt(2.0)
            sign = float(gap.min())
        return wall, sign, island

    def _l23_clear_curve_lead_red_s(self, l23, conf, kmax, dist, span, lead, v_max) -> float:
        """Segundos de alivio de adelanto (0 = off). Main tc∈[TC_MIN,TC_MAX); early opc. en [EARLY_MIN,TC_MIN)."""
        red_main = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_LEAD_REDUCTION_S", 0.0) or 0.0)
        red_early = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_LEAD_REDUCTION_EARLY_S", 0.0) or 0.0)
        if not l23 or self.follower is None or (red_main <= 0.0 and red_early <= 0.0):
            return 0.0
        tc = float(getattr(self, "_tc_max", 0) or 0)
        tc_lo = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_LEAD_TC_MIN", 5))
        tc_hi = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_LEAD_TC_MAX", 11))
        tc_early = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_LEAD_TC_EARLY_MIN", 5))
        if tc_lo <= tc < tc_hi and red_main > 0.0:
            red_s = red_main
        elif tc_early <= tc < tc_lo and red_early > 0.0:
            red_s = red_early
        else:
            return 0.0
        if self.upload or self._delay_left is not None or self._job is not None:
            return 0.0
        if abs(float(self.follower.cte)) > float(getattr(C, "ROUTE_CTE_SLOW_MM", 40.0)):
            return 0.0
        inside = dist <= span
        if not np.any(inside):
            return 0.0
        head_k = kmax[inside][:min(8, int(inside.sum()))]
        if bool(getattr(C, "ROUTE_L23_CLEAR_CURVE_PURSUIT_GATE", False)) and self.follower is not None:
            r = self.follower.route
            n = len(r.kappa)
            win = int(C.ROUTE_PROFILE_KAPPA_WIN)
            step = r.length_mm / n
            i = max(self.follower.i, 0)
            m = int(span / step) + 1
            idx = (i + np.arange(-win, m + win)) % n
            j = idx[win:win + m]
            pk = _pursuit_kappa(r, j, float(C.ROUTE_LOOKAHEAD_MM),
                                getattr(C, "ROUTE_L23_LEFT_K_FACTOR", None) if float(getattr(self, "_tc_max", 0) or 0)
                                < float(getattr(C, "ROUTE_L23_LEFT_K_TC_MAX", 12)) else None)
            head_k = pk[inside][:min(8, int(inside.sum()))]
        if head_k.size and float(np.max(head_k)) > 1.0 / 300.0:
            return 0.0
        extra = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_CLEAR_MM", 50.0))
        sign_x = float(getattr(C, "ROUTE_L23_CLEAR_CURVE_SIGN_EXTRA_MM", 0.0) or 0.0)
        base = float(getattr(C, "ROUTE_FULL_SOFT_CLEAR_MM", 100.0))
        w, s, isl = self._offset_body(conf or {})
        if min(w, isl) < base + extra:
            return 0.0
        if s < base + extra + sign_x:
            return 0.0
        return red_s

    def _l1_return_zone(self, r, j, conf, reach_mm: float) -> np.ndarray:
        """Muestras j de la ruta en la esquina que sigue a una señal confirmada que obliga a ir afuera (verde CW,
        rojo CCW) en la segunda mitad de su recta, si la recta siguiente tiene asientos sin ver: desde la señal
        hasta reach_mm pasada la 1a columna de la recta siguiente (along 1000)."""
        out = np.zeros(len(j), dtype=bool)
        unk_secs = getattr(self, "_unk_secs", None)
        if not unk_secs or not conf:
            return out
        order = RR._order(r.direction)
        outside = "Green" if r.direction == "CW" else "Red"
        px, py = r.x[j], r.y[j]
        for (sec, seat), color in conf.items():
            if color != outside or sec not in order or seat not in SEATS:
                continue
            if order[(order.index(sec) + 1) % 4] not in unk_secs:
                continue
            sx, sy = section_to_world(sec, *SEATS[seat])
            s = RR._sec(sec, r.direction)
            along, _ = s.frame(sx, sy)
            if along < 1500.0:
                continue
            nx = RR._sec(order[(order.index(sec) + 1) % 4], r.direction)
            after = (px - sx) * s.f[0] + (py - sy) * s.f[1] >= 0.0
            upto = (px - nx.c0[0]) * nx.f[0] + (py - nx.c0[1]) * nx.f[1] <= 1000.0 + reach_mm
            out |= after & upto
        return out

    def _sign_xy(self, conf, empty) -> np.ndarray:
        """Posiciones (x, y) en mm del tapete de las señales y asientos sin resolver.

        Todo asiento que no está marcado vacío: las confirmadas y las que aún no
        se saben (podrían ser señal). Mismo marco que la ruta (section_to_world).
        """
        pts = [section_to_world(sec, *SEATS[seat]) for sec, seat in self._all_seats()
               if (sec, seat) in conf or (sec, seat) not in empty]
        return np.asarray(pts, dtype=float).reshape(-1, 2)

    def _profile_pwm(self, signs=None, lap2=False, l23=False, l1=False, conf=None, parking=None) -> int | None:
        """PWM máximo según la curvatura por delante (perfil de velocidad).

        En cada muestra adelante: v_curva = sqrt(A_LAT/|κ|) acotada a [piso, max]
        (max en recta) y, para llegar a ella frenando con A_BRAKE desde la
        distancia d (menos la latencia), v_permitida = sqrt(v_curva² + 2·A·d).
        Las muestras a menos de ROUTE_PROFILE_SIGN_MM de una señal (signs, mm)
        tienen v_curva = base: se llega a la señal a velocidad base.
        Perfil v3 (ROUTE_PROFILE_MIN_PWM): el piso baja a MIN_PWM y, cerca de la
        señal, v_curva = min(v_curva, v_señal), donde v_señal sube lineal de MIN_PWM
        (a <= ROUTE_PROFILE_SIGN_NEAR_MM) a la base (en SIGN_MM); sin NEAR, la base.
        ROUTE_PROFILE_ISLAND_MM (si no es None): igual cerca de las 4 esquinas de la isla.
        ROUTE_PROFILE_BRAKE_FF_S (si no es None): al frenar hacia adelante pide menos (retraso del motor).
        ROUTE_PROFILE_TIGHT_KAPPA (si no es None): curvas más cerradas usan A_LAT_TIGHT.
        Manda la más lenta. None si el perfil está apagado o no hay ruta.
        """
        if not getattr(C, "ROUTE_PROFILE", False) or self.follower is None:
            return None
        r = self.follower.route
        n = len(r.kappa)
        K = float(C.ROUTE_PROFILE_K_MM_S_PER_PWM)
        pwm0 = float(C.ROUTE_PROFILE_PWM0)
        if l23 and getattr(C, "ROUTE_L23_K_MM_S_PER_PWM", None) is not None:
            K = float(C.ROUTE_L23_K_MM_S_PER_PWM)       # vueltas 2-3: el PWM lo lee el lazo del ESP (LAZO_K/PWM0_FWD)
            pwm0 = float(C.ROUTE_L23_PWM0)
        base = int(C.ROUTE_PROFILE_BASE_PWM)
        top = int(C.ROUTE_PROFILE_MAX_PWM)
        if l23 and getattr(C, "ROUTE_L23_MAX_PWM", None) is not None:
            top = int(C.ROUTE_L23_MAX_PWM)   # vueltas 2-3: techo propio en recta (None = el de la ruta)
        v_base = K * (base - pwm0)
        v_max = K * (top - pwm0)
        v_lead = v_max  # Conserva la distancia de anticipación al recortar el techo por batería.
        voltage = None
        if C.ROUTE_MOTOR_CURVE_LIVE:
            measured, received = getattr(self, "_motor_vbat_ack", (None, -math.inf))
            if time.monotonic() - received <= 1.0:
                voltage = measured
        if voltage is not None and voltage > 0:
            # Los PWM del perfil son perillas en escala virtual. El ESP
            # consigue esas velocidades invirtiendo la curva del motor.
            # Por encima de PWM físico 255 el pedido no es alcanzable.
            v_max = min(v_max, forward_curve(float(voltage))[-1][1])
            v_base = min(v_base, v_max)
        # Perfil v3: piso real del perfil (MIN_PWM, sin pasar de la base). None: la base.
        mn = getattr(C, "ROUTE_PROFILE_MIN_PWM", None)
        if l23 and getattr(C, "ROUTE_L23_MIN_PWM", None) is not None:
            mn = C.ROUTE_L23_MIN_PWM        # vueltas 2-3: piso del perfil propio (la 1 y la U no cambian)
        if l1 and getattr(C, "ROUTE_L1_MIN_PWM", None) is not None:
            mn = C.ROUTE_L1_MIN_PWM         # vuelta 1 (1<=tc<4): piso propio; salida, U y parking no cambian
        floor = base if mn is None else min(int(mn), base)
        v_min = K * (floor - pwm0)
        if voltage is not None and voltage > 0:
            v_min = min(v_min, v_max)
            top = min(top, int(v_max / K + pwm0 + 1e-9))
            floor = min(floor, top)
        # ROUTE_L23_HAZARD_MIN_PWM: en 2-3 el piso de señal/isla puede quedar abajo del piso general (curvas/rectas)
        hz = getattr(C, "ROUTE_L23_HAZARD_MIN_PWM", None) if l23 else None
        v_min_h = v_min if hz is None else min(v_min, K * (float(hz) - pwm0))
        tight_on = False
        corner_floor = None
        a_lat = float(C.ROUTE_PROFILE_A_LAT_MM_S2)
        a_brk = float(C.ROUTE_PROFILE_A_BRAKE_MM_S2)
        if l1 and getattr(C, "ROUTE_L1_A_LAT_MM_S2", None) is not None:
            a_lat = float(C.ROUTE_L1_A_LAT_MM_S2)   # vuelta 1: solo el perfil (la DP sigue con ROUTE_PROFILE_A_LAT_MM_S2)
        if l23:   # vueltas 2-3: frenado propio (sin tope del lazo el carro llega a ~830 mm/s)
            a_brk = float(getattr(C, "ROUTE_L23_A_BRAKE_MM_S2", None) or a_brk)
            a_lat = float(getattr(C, "ROUTE_L23_A_LAT_MM_S2", None) or a_lat)
            tc_l = float(getattr(self, "_tc_max", 0) or 0)
            lap_cut = float(getattr(C, "ROUTE_LAP23_BRAKE_TC_MAX", 8))
            if 4 <= tc_l < lap_cut:
                if getattr(C, "ROUTE_LAP2_L23_A_BRAKE_MM_S2", None) is not None:
                    a_brk = float(C.ROUTE_LAP2_L23_A_BRAKE_MM_S2)
            elif lap_cut <= tc_l < 11:
                if getattr(C, "ROUTE_LAP3_L23_A_BRAKE_MM_S2", None) is not None:
                    a_brk = float(C.ROUTE_LAP3_L23_A_BRAKE_MM_S2)
        win = int(C.ROUTE_PROFILE_KAPPA_WIN)
        # Adelanto por latencia a la velocidad máxima (conservador).
        lat_s = float(C.ROUTE_PROFILE_LATENCY_S)
        if l23 and getattr(C, "ROUTE_L23_LATENCY_S", None) is not None:
            lat_s = float(C.ROUTE_L23_LATENCY_S)   # vueltas 2-3: menos adelanto = suelta el freno antes
        if l23:
            tc_l = float(getattr(self, "_tc_max", 0) or 0)
            lap_cut = float(getattr(C, "ROUTE_LAP23_BRAKE_TC_MAX", 8))
            if 4 <= tc_l < lap_cut and getattr(C, "ROUTE_LAP2_L23_LATENCY_S", None) is not None:
                lat_s = float(C.ROUTE_LAP2_L23_LATENCY_S)
            elif lap_cut <= tc_l < 11 and getattr(C, "ROUTE_LAP3_L23_LATENCY_S", None) is not None:
                lat_s = float(C.ROUTE_LAP3_L23_LATENCY_S)
        lead = v_lead * lat_s
        horizon = C.ROUTE_L23_PROFILE_HORIZON_MM if l23 else None
        span = float(C.ROUTE_PROFILE_HORIZON_MM if horizon is None else horizon) + lead
        step = r.length_mm / n
        m = int(span / step) + 1
        i = max(self.follower.i, 0)
        # Anillo cerrado: índices módulo n. Ventana ±win para |κ| máximo móvil.
        idx = (i + np.arange(-win, m + win)) % n
        j = idx[win:win + m]
        if lap2 or (l1 and getattr(C, "ROUTE_L1_PURSUIT_KAPPA", False)):
            # 12-03 (809): en la vuelta 1 la κ cruda (máximo móvil) dejaba el perfil en el piso 235 en todo el
            # slalom de E (~0.65 m/s); la vuelta 2 con la κ del pure pursuit lo hace a 1.0-1.2 m/s.
            # ROUTE_L23_PROFILE_LOOKAHEAD_MM: en vueltas 2-3 el ESP sigue con RUTA_LOOKAHEAD_L23_MM (340), no 200
            la = getattr(C, "ROUTE_L23_PROFILE_LOOKAHEAD_MM", None) if l23 else None
            kmax = _pursuit_kappa(r, j, float(C.ROUTE_LOOKAHEAD_MM if la is None else la), getattr(C, "ROUTE_L23_LEFT_K_FACTOR", None) if (l23 and float(getattr(self, "_tc_max", 0) or 0) < float(getattr(C, "ROUTE_L23_LEFT_K_TC_MAX", 12))) else None)
        else:
            _k = r.kappa[idx]
            _f = getattr(C, "ROUTE_PROFILE_LEFT_K_FACTOR", None)   # kappa + = izquierda
            kmax = np.lib.stride_tricks.sliding_window_view(np.abs(_k) * (np.where(_k > 0.0, float(_f), 1.0) if _f else 1.0), 2 * win + 1).max(axis=1)
        dist = np.mod(r.s[j] - r.s[i], r.length_mm)
        d = np.maximum(dist - lead, 0.0)
        tight = getattr(C, "ROUTE_PROFILE_TIGHT_KAPPA", None)
        a_c = a_lat if tight is None else np.where(
            kmax > float(tight), float(getattr(C, "ROUTE_PROFILE_A_LAT_TIGHT_MM_S2", 1500.0)), a_lat)
        clear_a = (C.ROUTE_L23_PROFILE_CLEAR_A_LAT_MM_S2 if l23 else
                   C.ROUTE_L1_PROFILE_CLEAR_A_LAT_MM_S2 if l1 else None)
        legacy_a = C.ROUTE_L23_A_LAT_LIBRE_MM_S2 if l23 else None
        clear_floor = C.ROUTE_L23_PROFILE_CLEAR_MIN_PWM if l23 else None
        curve_min = v_min
        if clear_a is not None or legacy_a is not None or clear_floor is not None:
            preview = (int(math.ceil(C.ROUTE_PROFILE_CLEAR_PREVIEW_MM / step))
                       if clear_a is not None or clear_floor is not None else 0)
            ahead = (i + np.arange(m + preview)) % n
            x, y = r.x[ahead], r.y[ahead]
            island = np.hypot(np.maximum(np.abs(x) - INNER_HALF_MM, 0.0),
                              np.maximum(np.abs(y) - INNER_HALF_MM, 0.0))
            hazard = island
            if signs is not None and len(signs):
                sign_dist = np.hypot(x[:, None] - signs[None, :, 0],
                                     y[:, None] - signs[None, :, 1]).min(axis=1)
                hazard = np.minimum(hazard, sign_dist)
            threshold = C.ROUTE_L23_LIBRE_HAZ_MM
            if legacy_a is not None:
                a_c = np.where((hazard[:m] >= threshold) & (a_c == a_lat), legacy_a, a_c)
            if clear_a is not None or clear_floor is not None:
                wall = OUTER_HALF_MM - np.maximum(np.abs(x), np.abs(y))
                # The wall is a continuous boundary. Use its own centerline buffer.
                reserve = np.minimum(hazard - threshold, wall - 150.0)
                reserve = np.lib.stride_tricks.sliding_window_view(reserve, preview + 1).min(axis=1)
                fraction = np.clip(reserve / 150.0, 0.0, 1.0)
                if clear_a is not None:
                    a_c = np.where(a_c == a_lat, a_lat + fraction * (max(clear_a, a_lat) - a_lat), a_c)
                if clear_floor is not None:
                    raised = max(v_min, min(v_max, K * (clear_floor - pwm0)))
                    curve_min = np.where(a_c < a_lat, v_min, v_min + fraction * (raised - v_min))
        v_c = np.where(kmax < 1e-9, v_max,
                       np.clip(np.sqrt(a_c / np.maximum(kmax, 1e-12)), curve_min, v_max))
        v_c_curve = v_c
        inside_t1 = np.zeros(j.size, dtype=bool)
        if l23:
            # En la salida hacia T1 interior, el subviraje se come la reserva
            # lateral. Anticipar con el perfil de frenado y permitir bajar del
            # piso normal mientras el giro todavía exige aceleración lateral.
            lookahead = float(C.ROUTE_LOOKAHEAD_MM)
            reach = lookahead + C.ROBOT_LENGTH_MM
            seats = conf or {}
            order = RR._order(r.direction)
            inside, outside = ("Red", "Green") if r.direction == "CW" else ("Green", "Red")
            entry, exit_ = ("T2", "T1") if r.direction == "CW" else ("T1", "T2")
            for i_sec, sec in enumerate(order):
                # Dos señales de la fila interior en rectas consecutivas
                # obligan a pasar de fuera a dentro al salir de la esquina.
                if seats.get((sec, entry)) != inside or seats.get((order[i_sec - 1], exit_)) != outside:
                    continue
                sx, sy = section_to_world(sec, *SEATS[entry])
                section = RR._sec(sec, r.direction)
                along, _ = section.frame(sx, sy)
                if not 1000.0 <= along <= 1500.0:
                    continue
                dx, dy = r.x[j] - sx, r.y[j] - sy
                before = dx * section.f[0] + dy * section.f[1]
                inside_t1 |= (before <= 0.0) & (np.hypot(dx, dy) < reach)
            v_exit = np.sqrt(float(C.ROUTE_PROFILE_A_LAT_TIGHT_MM_S2)
                             / np.maximum(kmax, 1e-12))
            inside_t1 &= v_exit < v_c
            v_c = np.where(inside_t1, v_exit, v_c)
        if signs is not None and len(signs):
            # Cerca de una señal: velocidad base (la frenada de arriba llega a ella a base).
            sign_mm = float(getattr(C, "ROUTE_PROFILE_SIGN_MM", 300.0))
            if l23 and getattr(C, "ROUTE_L23_SIGN_MM", None) is not None:
                sign_mm = float(C.ROUTE_L23_SIGN_MM)   # vueltas 2-3: zona lenta de la señal más corta
            if l23 and getattr(C, "ROUTE_L23_SIGN_MM_L3", None) is not None and float(getattr(self, "_tc_max", 0) or 0) >= 8:
                sign_mm = float(C.ROUTE_L23_SIGN_MM_L3)   # vuelta 3 (tc 8..11): zona de señal propia (0 = sin tope)
            pxy = np.stack((r.x[j], r.y[j]), axis=1)                       # (m, 2)
            dd = np.hypot(pxy[:, None, 0] - signs[None, :, 0],
                          pxy[:, None, 1] - signs[None, :, 1]).min(axis=1)  # (m,)
            if mn is None:
                v_c = np.where(dd < sign_mm, v_base, v_c)                  # igual que antes
            else:
                # Cerca de señal: nunca más que v_señal ni que la curva (ya no se fuerza a la base).
                near = getattr(C, "ROUTE_PROFILE_SIGN_NEAR_MM", None)
                if l23 and getattr(C, "ROUTE_L23_SIGN_NEAR_MM", None) is not None:
                    near = C.ROUTE_L23_SIGN_NEAR_MM
                if near is None:
                    v_sign = np.full_like(dd, v_base)
                else:
                    near = float(near)
                    f = np.clip((dd - near) / max(sign_mm - near, 1.0), 0.0, 1.0)
                    v_sign = v_min_h + (v_base - v_min_h) * f
                tight_mm = getattr(C, "ROUTE_PROFILE_SIGN_TIGHT_MM", None)
                if tight_mm is not None and near is not None:
                    # Paso muy justo (centro de ruta a centro de señal < NEAR): baja de MIN_PWM hasta TIGHT_PWM en TIGHT_MM.
                    tight_mm = float(tight_mm)
                    v_t = K * (float(getattr(C, "ROUTE_PROFILE_SIGN_TIGHT_PWM", 110)) - pwm0)
                    g = np.clip((dd - tight_mm) / max(near - tight_mm, 1.0), 0.0, 1.0)
                    v_sign = np.where(dd < near, v_t + (v_min_h - v_t) * g, v_sign)
                    tight_on = True
                v_c = np.where(dd < sign_mm, np.minimum(v_c, v_sign), v_c)
            corner_sign = getattr(C, "ROUTE_L1_CORNER_SIGN", None)
            if l23:
                corner_sign = getattr(C, "ROUTE_L23_CORNER_SIGN", None)
            elif not self.fixed or float(getattr(self, "_tc_max", 0) or 0) >= 4:
                corner_sign = None
            if corner_sign:
                # El piso normal del perfil permite ~700 mm/s incluso al salir
                # de la esquina hacia una señal cercana. Se limita solo esa
                # curva; el mismo sobre de frenado anticipa y suelta el freno.
                vg = K * (float(corner_sign["pwm"]) - pwm0)
                dd_c = dd
                if l23 and corner_sign.get("inside_exit_only"):
                    # Re-paso por el interior al salir de curva: seleccionar por
                    # lado reglamentario y posición longitudinal del asiento.
                    pts = []
                    exit_end = 1000.0 + float(corner_sign.get("exit_mm", 500.0))
                    for (sec, seat), color in (conf or {}).items():
                        if (color == "Red") != (r.direction == "CW"):
                            continue
                        xy = section_to_world(sec, *SEATS[seat])
                        along, _ = RR._sec(sec, r.direction).frame(*xy)
                        if 1000.0 <= along <= exit_end:
                            pts.append(xy)
                    if pts:
                        sx, sy = np.asarray(pts).T
                        dd_c = np.hypot(pxy[:, None, 0] - sx, pxy[:, None, 1] - sy).min(axis=1)
                    else:
                        dd_c = np.full_like(dd, np.inf)
                elif corner_sign.get("unk_only"):
                    # solo asientos aún sin resolver (la ruta puede cambiar de lado): los confirmados ya los traza la DP
                    u = getattr(self, "_unk_pts", None)
                    u = np.empty((0, 2)) if u is None else np.asarray(u, dtype=float).reshape(-1, 2)
                    if corner_sign.get("inner_island"):
                        # orillas970/976: N/T1R y E/T2R (fila interna, por el lado de la isla) ya confirmadas: el
                        # piso de la vuelta 1 (~0.8 m/s) metía la S entre isla y señal sin alcanzar a girar.
                        ins = [section_to_world(sec, *SEATS[seat]) for (sec, seat), color in (conf or {}).items()
                               if seat in ("T1", "T2", "X1") and (color == "Red") == (r.direction == "CW")]
                        if ins:
                            u = np.vstack((u, np.asarray(ins, dtype=float)))
                    dd_c = np.full_like(dd, 1e9) if not len(u) else np.hypot(pxy[:, None, 0] - u[None, :, 0], pxy[:, None, 1] - u[None, :, 1]).min(axis=1)
                reach = float(corner_sign.get("mm", 350.0))
                if not l23 and corner_sign.get("selective") and parking:
                    # Preserve the original reach around the stall and around
                    # confirmed outer-row signs immediately after a corner.
                    risk = [section_to_world(parking, 0.0, self.park_w)]
                    for sec, seat in conf or ():
                        if seat.startswith("X"):
                            xy = section_to_world(sec, *SEATS[seat])
                            along, _ = RR._sec(sec, r.direction).frame(*xy)
                            if 1000.0 <= along <= 1500.0:
                                risk.append(xy)
                    sx, sy = np.asarray(risk).T
                    risk_mm = float(corner_sign.get("risk_mm", 550.0))
                    close = np.any(np.hypot(pxy[:, None, 0] - sx,
                                            pxy[:, None, 1] - sy) < risk_mm, axis=1)
                    if "other_pwm" in corner_sign:
                        other_v = K * (float(corner_sign["other_pwm"]) - pwm0)
                        vg = np.where(close, vg, other_v)
                    reach = np.where(close, reach, float(corner_sign.get("other_mm", 240.0)))
                near_curve = ((dd_c < reach)
                              & (kmax > 1.0 / float(corner_sign.get("radius_mm", 400.0))))
                if not l23 and corner_sign.get("return_pwm") is not None:
                    back = self._l1_return_zone(r, j, conf, float(corner_sign.get("return_mm", 300.0)))
                    if back.any():
                        # Esquina tras esquivar hacia afuera (verde CW / rojo CCW al final de la recta) con la recta
                        # siguiente sin ver: el plan regresa a la isla al límite del radio; a velocidad de vuelta 1
                        # el carro salía ~10 cm más abierto, el replan ya no cabía por dentro de la 1a señal
                        # interior y se iba por la pared (rojo visto encima).
                        v_r = K * (float(corner_sign["return_pwm"]) - pwm0)
                        v_c = np.where(back, np.minimum(v_c, v_r), v_c)
                        lo_r = int(corner_sign["return_pwm"])
                        corner_floor = lo_r if corner_floor is None else min(corner_floor, lo_r)
                if l23 and "a_lat_mm_s2" in corner_sign:
                    # Escalar el tope con la demanda lateral de la curva.
                    vg = np.maximum(vg, np.sqrt(float(corner_sign["a_lat_mm_s2"]) / np.maximum(kmax, 1e-12)))
                v_c = np.where(near_curve, np.minimum(v_c, vg), v_c)
                if np.any(near_curve):
                    corner_floor = int(corner_sign["pwm"])
            osm = getattr(C, "ROUTE_L23_OUTER_SIGN_MM", None)
            outer = signs[np.maximum(np.abs(signs[:, 0]), np.abs(signs[:, 1])) >= 1000.0] if (l23 and osm is not None) else ()
            if len(outer):
                # Señales de la fila exterior (X1/X2, a ~1100 mm): entre ellas y la pared quedan ~140 mm por lado, a tope de velocidad se rozan.
                dd_o = np.hypot(pxy[:, None, 0] - outer[None, :, 0], pxy[:, None, 1] - outer[None, :, 1]).min(axis=1)
                on, osm = float(C.ROUTE_L23_OUTER_NEAR_MM), float(osm)
                v_om = K * (float(C.ROUTE_L23_OUTER_PWM) - pwm0)
                v_o = v_om + (v_base - v_om) * np.clip((dd_o - on) / max(osm - on, 1.0), 0.0, 1.0)
                v_c = np.where(dd_o < osm, np.minimum(v_c, v_o), v_c)
        if getattr(C, "ROUTE_PROFILE_ISLAND_MM", None) is not None:
            # Holgura a la caja de la isla (caras). Antes solo 4 esquinas: en recta pegado
            # a una cara (orillas219) no frenaba.
            h = float(INNER_HALF_MM)
            pxy = np.stack((r.x[j], r.y[j]), axis=1)                       # (m, 2)
            di = np.hypot(np.maximum(np.abs(pxy[:, 0]) - h, 0.0),
                          np.maximum(np.abs(pxy[:, 1]) - h, 0.0))
            isl_mm = float(C.ROUTE_PROFILE_ISLAND_MM)
            isl_near = float(getattr(C, "ROUTE_PROFILE_ISLAND_NEAR_MM", 200.0))
            f = np.clip((di - isl_near) / max(isl_mm - isl_near, 1.0), 0.0, 1.0)
            v_isl = v_min_h + (v_base - v_min_h) * f
            v_c = np.where(di < isl_mm, np.minimum(v_c, v_isl), v_c)
        k_pursuit = None
        if l23 and bool(getattr(C, "ROUTE_L23_CLEAR_CURVE_CURVE_K_PURSUIT", False)):
            tc_l = float(getattr(self, "_tc_max", 0) or 0)
            lap_cut = float(getattr(C, "ROUTE_LAP23_BRAKE_TC_MAX", 8))
            if tc_l >= lap_cut:
                k_pursuit = _pursuit_kappa(r, j, float(C.ROUTE_LOOKAHEAD_MM),
                                           getattr(C, "ROUTE_L23_LEFT_K_FACTOR", None) if tc_l
                                           < float(getattr(C, "ROUTE_L23_LEFT_K_TC_MAX", 12)) else None)
                v_c_curve = np.where(k_pursuit < 1e-9, v_max,
                                       np.clip(np.sqrt(a_c / np.maximum(k_pursuit, 1e-12)), v_min, v_max))
        red_s = self._l23_clear_curve_lead_red_s(l23, conf, kmax, dist, span, lead, v_max) if l23 else 0.0
        clear_ok = red_s > 0.0
        allowed = np.sqrt(v_c ** 2 + 2.0 * a_brk * d)
        if clear_ok:
            red = red_s * v_max
            d_red = np.maximum(dist - max(lead - red, 0.0), 0.0)
            curve_dom = (v_c_curve <= v_c + 1.0) & ~inside_t1
            allowed_curve = np.sqrt(v_c_curve ** 2 + 2.0 * a_brk * d_red)
            allowed = np.where(curve_dom, allowed_curve, allowed)
        inside = np.nonzero(dist <= span)[0]
        k_min = inside[int(np.argmin(allowed[inside]))]
        v_allow = min(v_max, float(allowed[k_min]))
        lo = floor if corner_floor is None else min(floor, corner_floor)
        ff = getattr(C, "ROUTE_PROFILE_BRAKE_FF_S", None)
        if clear_ok and bool(getattr(C, "ROUTE_L23_CLEAR_CURVE_NO_FF", False)):
            ff = None
        if ff is not None and d[k_min] > 0.0 and v_allow < v_max:
            # Frenando hacia una muestra de adelante: se adelanta el retraso del motor.
            v_allow -= float(ff) * a_brk
            lo = min(floor, int(getattr(C, "ROUTE_PROFILE_BRAKE_FLOOR_PWM", 60)))
        if tight_on:
            lo = min(lo, int(getattr(C, "ROUTE_PROFILE_SIGN_TIGHT_PWM", 110)))
        if inside_t1[k_min]:
            lo = min(lo, int(C.ROUTE_PROFILE_BRAKE_FLOOR_PWM))
        pwm = v_allow / K + pwm0
        return int(round(min(max(pwm, lo), top)))

    def _force_wait(self, pose, dm=None) -> bool:
        """Cinta ya a la vista pero sin votos (aún más allá de los 600 mm de la ventana): el cajón
        ancho la deja 500+ mm después del final supuesto de la recta y forzar daba la media del sonar
        (gemelo s3/s7: -80 mm, 12 giros no). Espera hasta ROUTE_FIX_FORCE_WAIT_MM de avance."""
        wmm = float(getattr(C, "ROUTE_FIX_FORCE_WAIT_MM", 0.0))
        o = self.orange
        # CCW: la cinta que cruza el carril es la azul y entra a la vista ~200 mm después del final supuesto
        # de la recta, se vea o no la naranja (2026-11-23 22:26: sin naranja forzó en y=-250 con los ToF,
        # δ -98 / masa 0.48; la azul salió en el video 200 mm después; la pose quedó 217 mm corrida y chocó
        # con S/T3). Con ROUTE_FIX_BLUE_WAIT espera igual que con la naranja a la vista.
        azul = (getattr(C, "ROUTE_FIX_BLUE_WAIT", False) and getattr(C, "ROUTE_FIX_BLUE", False)
                and dm is not None and dm.direction == "CCW")
        # orillas357/430: UN voto lejano/oblicuo forzaba el arranque. Con ROUTE_FIX_FORCE_WAIT_LINE_N=N sigue esperando
        # (mismos topes de abajo) hasta N votos consistentes (span <= DECIDE_SPAN) o un voto azul.
        nl = int(getattr(C, "ROUTE_FIX_FORCE_WAIT_LINE_N", 0) or 0)
        if self._line_d and nl > 0 and "azul" not in self._line_vote_src:
            sp = getattr(C, "ROUTE_FIX_LINE_DECIDE_SPAN_MM", None)
            last = self._line_d[-nl:]
            ok = len(last) >= nl and (sp is None or max(last) - min(last) <= float(sp))
        else:
            ok = bool(self._line_d)
        if wmm <= 0.0 or ok or not (self._line_d or azul or (o and o.get("seen") and not o.get("dead_reckoned"))):
            return False
        w0 = self.__dict__.setdefault("_wait0", (pose[0], pose[1]))
        self._wait_n = getattr(self, "_wait_n", 0) + 1
        nmax = getattr(C, "ROUTE_FIX_WAIT_FRAMES", None)   # parado (rv=0) la distancia no crece: tope por cuadros
        if nmax is not None and self._wait_n > int(nmax):
            return False
        return math.hypot(pose[0] - w0[0], pose[1] - w0[1]) < wmm

    def _past_straight(self, dm, pose) -> bool:
        """El frente del carro ya llegó (en el marco supuesto) al final de la recta del cajón."""
        _h, w = world_to_section(dm.parking, pose[0], pose[1])
        sgn = 1.0 if dm.direction == "CW" else -1.0
        front = w + sgn * RR._FRONT_MM
        return front >= 1900.0 if sgn > 0 else front <= 1100.0

    def _line_median(self, last: int | None = None) -> float:
        d = self._line_d[-last:] if last else self._line_d
        srcs = self._line_vote_src[-len(d):] if last else self._line_vote_src
        if getattr(C, "ROUTE_FIX_LINE_VOTE_REJECT", False):
            pix = [d[i] for i, s in enumerate(srcs) if s == "pix"]
            if pix:
                return float(np.median(pix))
        return float(np.median(d))

    def _cw_line_overshoot(self, dm, delta: float) -> bool:
        # En CW, pix y recta pueden repetir la misma asociación naranja errónea
        # (orillas586/593). Si adelanta más que el cajón máximo, esperar a la
        # azul, que tiene su propia geometría y su decisión de tres votos.
        return (dm.direction == "CW" and getattr(C, "ROUTE_FIX_BLUE", False)
                and self.fix.w0_guess + delta > PARK_W_MAX)

    def _stable_line_delta(self, dm, n: int) -> float | None:
        last = self._line_d[-n:]
        q1, q3 = np.percentile(last, [25, 75])
        # El IQR solo no detecta deriva (gemelo s33: -369..-465).
        span = getattr(C, "ROUTE_FIX_LINE_DECIDE_SPAN_MM", None)
        delta = self._line_median(last=n)
        if (q3 - q1 <= float(getattr(C, "ROUTE_FIX_LINE_DECIDE_IQR_MM", 60.0))
                and (span is None or max(last) - min(last) <= float(span))
                and self._line_ok(float(np.median(last)))
                and not self._cw_line_overshoot(dm, delta)):
            return delta
        return None

    def _recta_vote_span(self) -> float:
        srcs = self._line_vote_src
        rv = [self._line_d[i] for i, s in enumerate(srcs) if s == "recta"]
        return float(max(rv) - min(rv)) if len(rv) >= 2 else 0.0

    def _pix_blind_heading_ok(self, pose, lim=None) -> bool:
        """Mediana pix en arranque ciego solo con el carro ya en la recta del cajón (no en maniobra INICIO)."""
        if self.fixed or not getattr(C, "ROUTE_FIX_PIX_AT_INICIO", False):
            return True
        if lim is None:
            lim = getattr(C, "ROUTE_FIX_PIX_BLIND_MAX_HEADING_DEG", None)
        if lim is None:
            return True
        # Eje del cajón en mundo: rumbo paralelo a axis = atan2(ax, ay).
        ax, ay = self.axis
        h_ax = math.degrees(math.atan2(ax, ay))
        err = abs((pose[2] - h_ax + 180.0) % 360.0 - 180.0)
        err = min(err, abs((pose[2] - h_ax - 180.0 + 180.0) % 360.0 - 180.0))
        return err <= float(lim)

    @staticmethod
    def _tof_has_start_peak(mass: float) -> bool:
        return mass >= C.ROUTE_FIX_PIX_INICIO_TOF_MASS_MAX

    def _pix_inicio_vote_ok(self, d: float) -> bool:
        """Comprueba si todavía se pueden acumular votos geométricos de la cinta."""
        if self.fix is None:
            return True
        ni = int(getattr(C, "ROUTE_FIX_LINE_TOF_MIN_INFORM", 3))
        if getattr(C, "ROUTE_FIX_PIX_INICIO_IF_TOF_WEAK", False) and self.fix.n_inform > 0:
            if not C.ROUTE_FIX_LINE_WEIGH_TOF:
                return False
            # Un retorno informativo todavía puede dejar varios avances plausibles.
            # Solo se prefiere el ToF cuando acumula masa en una hipótesis.
            _, mass = self.fix.estimate(float(C.ROUTE_FIX_WIN_MM))
            if self._tof_has_start_peak(mass):
                return False
        if self.fix.n_inform >= ni and not self._line_ok(d):
            return False
        return True

    def _line_vote_append(self, d: float, src: str) -> bool:
        d = float(d)
        margin = C.ROUTE_FIX_FIT_MARGIN_MM
        if (margin is not None and src == "linea" and self.fix is not None
                and not PARK_W_MIN - margin <= self.fix.w0_guess + d <= PARK_W_MAX + margin):
            return False
        if getattr(C, "ROUTE_FIX_LINE_VOTE_REJECT", False):
            pix = [self._line_d[i] for i, s in enumerate(self._line_vote_src) if s == "pix"]
            if src == "recta" and pix:
                med = float(np.median(pix))
                mad = float(np.median(np.abs(np.array(pix) - med))) or 15.0
                k = float(getattr(C, "ROUTE_FIX_LINE_VOTE_K_MAD", 2.5))
                if abs(d - med) > k * max(mad, 12.0):
                    print(f"[FIXVOTE] recta d={d:+.0f} rechazada vs pix med={med:+.0f}", flush=True)
                    return False
            if src == "recta" and self._recta_vote_span() >= float(getattr(C, "ROUTE_FIX_LINE_RECTA_DRIFT_MM", 40.0)):
                return False
        self._line_d.append(d)
        self._line_vote_src.append(src)
        return True

    def _line_vote(self, dm, pose):
        """δ del cajón según la línea naranja. Con `_pix` (pixeles de cinta del frame,
        corner_lines._center_pix): cada pixel llevado al mundo con la pose supuesta da
        un δ, y el voto es la mediana. Si no, el punto de la recta ajustada en la
        columna central del BEV."""
        if getattr(C, "ROUTE_FIX_BLUE", False):
            self._blue_vote(dm, pose)
        o = self.orange
        pix = o.get("_pix") if o else None
        if o and getattr(C, "ROUTE_FIX_PIX_LINE", False):
            # Voto por línea: con todos los pixeles naranjas de la franja, aunque el tracker no
            # haya aceptado la cinta en este frame (sol: core 0; señal roja tomada como cinta).
            pall = o.get("_pix_all")
            if pall is not None and len(pall) >= int(getattr(C, "ROUTE_FIX_LINE_MIN_PIX", 25)):
                self._pix_line_vote(dm, pose, np.asarray(pall, float))
            return
        if C.ROUTE_FIX_RAW_TAPE_GEOMETRY and o and self._pix_blind_heading_ok(pose):
            raw = o.get("_pix_all")
            # Solo si los píxeles del tracker no dan una línea: con una línea del tracker (ac2) el voto
            # ciego tomó otra cinta (+44 vs +432, choque S/T4 a 4.35 s), y el voto normal era el bueno.
            tr_line = (pix is not None and len(pix) >= int(C.ROUTE_FIX_LINE_MIN_PIX)
                       and pix_line_delta(np.asarray(pix, float), pose, np.array(self.axis), dm.direction,
                                          self._fwd_add(dm)) is not None)
            if (raw is not None and len(raw) >= int(C.ROUTE_FIX_LINE_MIN_PIX) and not tr_line
                    and self._pix_line_vote(dm, pose, np.asarray(raw, float), blind=True)):
                return
        # Con pixeles crudos del frame no hace falta que el tracker ya haya persistido la línea
        if not o or o.get("dead_reckoned") or not (o.get("seen") or (
                pix is not None and getattr(C, "ROUTE_FIX_PIX_RAW", False))):
            return
        if pix is not None and len(pix) >= int(getattr(C, "ROUTE_FIX_LINE_MIN_PIX", 25)):
            if self._pix_vote(dm, pose, np.asarray(pix, float)):
                return
        elif getattr(C, "ROUTE_FIX_LINE_PIX", False) and getattr(self, "_pix_ok", None) is not False:
            return
        if not o.get("line") or (pix is None and getattr(C, "ROUTE_FIX_LINE_FRESH", None)):
            # Sin _pix la cinta no se vio en ESTE frame y la recta es la sostenida: con la pose
            # avanzando el voto se arrastra ~1 frame de avance (gemelo N30 s34: -436 -> -81, verdad -680).
            # Con pixeles, sin _pix este frame no se vota: la recta que queda es la
            # SOSTENIDA de frames anteriores y con la pose avanzando arrastraba el
            # voto ~10 mm/frame (gemelo s19: de +327 a +74).
            return
        if (getattr(C, "ROUTE_FIX_PIX_AT_INICIO", False) and not self.fixed
                and o.get("src") == "col"):
            ny = o.get("near_y")
            band = int(o.get("band") or 0)
            max_band = int(getattr(C, "ROUTE_FIX_PIX_INICIO_MAX_BAND", 750))
            if (ny is not None and float(ny) >= float(getattr(C, "ROUTE_FIX_PIX_INICIO_MIN_Y", 150.0))
                    and band <= max_band):
                pall = o.get("_pix_all")
                if pall is None or len(np.asarray(pall)) == 0:
                    pall = o.get("_pix")
                if pall is not None and len(pall) >= int(getattr(C, "ROUTE_FIX_LINE_MIN_PIX", 25)):
                    res = pix_line_delta(np.asarray(pall, float), pose, np.array(self.axis), dm.direction,
                                         self._fwd_add(dm))
                    if res is not None and self._pix_inicio_vote_ok(res[0]):
                        self._pix_line_vote(dm, pose, np.asarray(pall, float))
                        return
                    weak = (getattr(C, "ROUTE_FIX_PIX_INICIO_IF_TOF_WEAK", False)
                            and self.fix is not None and self.fix.n_inform > 0)
                    if not weak:
                        return
        if getattr(C, "ROUTE_FIX_LINE_FRESH", None) and not o.get("_fresh", True):
            return   # recta sostenida de frames anteriores (orillas416: votó δ=-923 con la cinta congelada)
        vx, vy, x0, y0 = o["line"]
        if abs(vx) < 1e-6:
            return
        by = y0 + (float(C.ROBOT_BEV_X) - x0) * vy / vx
        fwd = (C.ROBOT_BEV_Y - by) * C.MM_PER_PX + float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0)) + self._fwd_add(dm)
        if not 100.0 <= fwd <= 600.0:
            return
        k = int(getattr(C, "ROUTE_FIX_LINE_LAG_FRAMES", 0))
        if len(self._pre_poses) > k:
            pose = self._pre_poses[-1 - k]   # pose del momento de la imagen (latencia cámara->ACK)
        lim = getattr(C, "ROUTE_FIX_RECTA_MAX_DEG", None)
        if lim is not None:
            # Gemelo 12-01 (160 semillas): con el carro a 40-60° de la recta (girando en la esquina) el voto
            # sale +110..+150 mm corrido; a <=30° ~0. Cinco así decidían el arranque y la T1 de la salida se chocaba.
            ax, ay = self.axis
            off = abs((pose[2] - math.degrees(math.atan2(ax, ay)) + 180.0) % 360.0 - 180.0)
            if min(off, 180.0 - off) > float(lim):
                return
        h = math.radians(pose[2])
        p = np.array([pose[0] + fwd * math.sin(h), pose[1] + fwd * math.cos(h)])
        a = np.array(self.axis)
        span = PARK_W_MAX - PARK_W_MIN
        # Holgura más allá del rango del reglamento (el δ final se recorta en _apply_fix). Con 150 la
        # cinta buena quedaba fuera y votaba la de otra esquina (corridas 100-102: SW a 9 cm daba
        # +166..+192 y la NE a 1.4 m -565 -> isla).
        mg = float(getattr(C, "ROUTE_FIX_LINE_RANGE_MARGIN_MM", 150.0))
        lo, hi = (-mg, span + mg) if dm.direction == "CW" else (-span - mg, mg)
        best = None
        # 2026-11-27 (orillas357, arranque desde atrás): en CCW la naranja va a ~30° y se ve en la orilla; tomada de frente votó -552 (la azul +230).
        for (sx, sy), (ex, ey) in orange_segments():
            u = np.array([ex - sx, ey - sy], dtype=float); u /= np.linalg.norm(u)
            n = np.array([-u[1], u[0]])
            if abs(n @ a) < float(getattr(C, "ROUTE_FIX_LINE_MIN_NA", 0.3)):
                continue
            d = (n @ np.array([sx, sy]) - n @ p) / (n @ a)
            dist = math.hypot(sx - p[0], sy - p[1])
            if lo <= d <= hi and (best is None or dist < best[1]):
                best = (float(d), dist)
        if best is not None:
            if self._line_vote_append(best[0], "recta"):
                print(f"[FIXVOTE] recta d={best[0]:+.0f} fwd={fwd:.0f} by={by:.1f} pose=({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f})", flush=True)

    def _blue_vote(self, dm, pose) -> None:
        """δ del cajón con la cinta AZUL (la que cruza el carril en CCW, |n·a| 0.87; la naranja ahí va a
        30° y en salidas rectas nunca pasa enfrente: corridas 125/128 decididas a la fuerza con 0 votos).
        Máscara HSV del BEV (cinta H 99-107 S 98-195 V 110-146; paredes V~40), componente más grande
        (los falsos son manchas chicas), pixeles a fwd <= ROUTE_FIX_BLUE_FAR_MM llevados al tapete con la
        pose de hace ROUTE_FIX_LINE_LAG_FRAMES; voto = mediana del δ por pixel contra el segmento azul
        más cercano. Offline 2026-11-21 (lag 14): 126 −82 vs −83 medido, 128 −118 vs −88."""
        res = self._blue_delta(dm, pose)
        if res is None:
            return
        d, n, c, pose = res
        if getattr(C, "ROUTE_FIX_BLUE_AHEAD_ONLY", False):
            # orillas686/687: saliendo del cajón de frente a la isla vio la azul que queda ATRÁS (y-460 con el
            # carro en y-300, CW) como la de adelante: δ +1.1 m, cajón en 1696 y la pose se teletransportó.
            ax, ay = self.axis   # w crece así; en CCW la vuelta va al revés
            sg = 1.0 if dm.direction == "CW" else -1.0
            if sg * ((c[0] - pose[0]) * ax + (c[1] - pose[1]) * ay) < 0.0:
                print(f"[FIXVOTE] azul atrás ignorada d={d:+.0f} c=({c[0]:.0f},{c[1]:.0f}) "
                      f"pose=({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f})", flush=True)
                return
        self._line_vote_append(d, "azul")
        print(f"[FIXVOTE] azul d={d:+.0f} n={n} c=({c[0]:.0f},{c[1]:.0f}) "
              f"pose=({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f})", flush=True)

    def _post_blue(self, dm, ack, pose) -> None:
        """Cinta azul vista DESPUÉS de fijar el arranque, aún en la recta 1: corrige solo la pose.

        La cinta solo se ve los últimos ~15 frames de la recta y el arranque forzado se decide en ese mismo
        momento (2026-11-23: run 184 votó en el primer frame útil; la 185 decidió 14 frames antes con los ToF,
        δ −46 al revés, y la isla corrigió +203 mm en la esquina 1). La cinta es un punto fijo del tapete:
        con la pose ya corrida, la mediana de sus votos es el error que queda. El cajón no se toca."""
        n_min = int(getattr(C, "ROUTE_FIX_POST_BLUE_N", 0) or 0)
        if n_min <= 0 or self._post_blue_done:
            return
        rng = float(getattr(C, "ROUTE_FIX_POST_BLUE_MAX_MM", 250.0)) + 100.0
        if self._fix_n_votes <= 2:   # arranque forzado con 1-2 votos: la pose puede venir más corrida
            rng = max(rng, float(getattr(C, "ROUTE_FIX_POST_BLUE_FEWVOTE_RNG_MM", 0.0)))
        res = self._blue_delta(dm, pose, rng=rng)
        if res is None:
            return
        self._post_blue_d.append(res[0])
        if len(self._post_blue_d) < n_min:
            return
        last = self._post_blue_d[-n_min:]
        if max(last) - min(last) > float(getattr(C, "ROUTE_FIX_POST_BLUE_SPAN_MM", 60.0)):
            return
        r = float(np.median(last))
        cap = float(getattr(C, "ROUTE_FIX_POST_BLUE_MAX_MM", 250.0))
        cw_cap = getattr(C, "ROUTE_FIX_POST_BLUE_CW_MAX_MM", None)
        if dm.direction == "CW" and cw_cap is not None:
            cap = float(cw_cap)
        if self._fix_n_votes <= 2:
            cap = max(cap, float(getattr(C, "ROUTE_FIX_POST_BLUE_FEWVOTE_RNG_MM", 0.0)) - 100.0)
        self._post_blue_done = True
        if abs(r) > cap or abs(r) < float(getattr(C, "ROUTE_FIX_POST_BLUE_MIN_MM", 15.0)):
            print(f"[ROUTE] cinta azul tras el arranque: resto {r:+.0f} mm, no se aplica "
                  f"(votos {', '.join(f'{d:+.0f}' for d in self._post_blue_d)})", flush=True)
            return
        ax, ay = self.axis
        self.loc.shift(r * ax, r * ay)
        self.shift = float(self.shift) + r
        self._sync_map(dm, ack, self.loc.pose())
        print(f"[ROUTE] cinta azul tras el arranque: pose {r:+.0f} mm (δ pose total {self.shift:+.0f}; "
              f"votos {', '.join(f'{d:+.0f}' for d in self._post_blue_d)})", flush=True)

    def _blue_delta(self, dm, pose, rng=None):
        """(δ, n pixeles, centroide, pose usada) de la cinta azul en este frame, o None."""
        hsv = getattr(self, "bev_hsv", None)
        if hsv is None:
            return None
        lo_hsv, hi_hsv = getattr(C, "ROUTE_FIX_BLUE_HSV", ((95, 70, 60), (115, 255, 200)))
        mk = cv2.inRange(hsv, np.array(lo_hsv, np.uint8), np.array(hi_hsv, np.uint8))
        mk = cv2.morphologyEx(mk, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        nc, lab, st, _ = cv2.connectedComponentsWithStats(mk)
        if nc < 2:
            return None
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if st[k, cv2.CC_STAT_AREA] < int(getattr(C, "ROUTE_FIX_BLUE_MIN_AREA", 150)):
            return None
        ys, xs = np.nonzero(lab == k)
        fwd = (float(C.ROBOT_BEV_Y) - ys) * C.MM_PER_PX + float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0)) + self._fwd_add(dm)
        lat = (xs - float(C.ROBOT_BEV_X)) * C.MM_PER_PX
        sel = fwd <= float(getattr(C, "ROUTE_FIX_BLUE_FAR_MM", 700.0))
        if int(sel.sum()) < int(getattr(C, "ROUTE_FIX_BLUE_MIN_PIX", 80)):
            return None
        fwd, lat = fwd[sel], lat[sel]
        lag = int(getattr(C, "ROUTE_FIX_LINE_LAG_FRAMES", 0))
        if len(self._pre_poses) > lag:
            pose = self._pre_poses[-1 - lag]
        h = math.radians(pose[2])
        P = np.column_stack([pose[0] + fwd * math.sin(h) + lat * math.cos(h),
                             pose[1] + fwd * math.cos(h) - lat * math.sin(h)])
        c = P.mean(axis=0)
        a = np.array(self.axis)
        span = PARK_W_MAX - PARK_W_MIN
        mg = float(getattr(C, "ROUTE_FIX_LINE_RANGE_MARGIN_MM", 150.0))
        # La azul es inconfundible: su voto vale aunque la odometría de la salida se haya pasado más que el margen de la naranja
        # (orillas360/363: ~+355/+430 con margen 300 -> sin voto, arranque forzado al revés, rojo W/T2 fuera del mapa).
        mg = float(getattr(C, "ROUTE_FIX_BLUE_RANGE_MARGIN_MM", None) or mg)
        lo, hi = (-mg, span + mg) if dm.direction == "CW" else (-span - mg, mg)
        if rng is not None:
            lo, hi = -float(rng), float(rng)   # tras el arranque: el resto es chico, alrededor de 0
        sgn = 1.0 if dm.direction == "CW" else -1.0
        car = np.array(pose[:2], dtype=float)
        side = car - float(car @ a) * a   # del centro hacia el carril del cajón
        best = None
        for (sx, sy), (ex, ey) in blue_segments():
            # Solo la azul de la esquina de ADELANTE de este carril. En CW va oblicua (|n·a| 0.5) y el tope de 0.7
            # dejaba solo la de atrás: orillas569/570 la casaron con esa (δ -391 en vez de ~+600) y chocaron; sin azul
            # (571) no hubo voto en la recta y forzó el arranque pasada la esquina.
            s0 = np.array([sx, sy], dtype=float)
            if float(s0 @ a) * sgn <= 0.0 or float(s0 @ side) <= 0.0:
                continue
            u = np.array([ex - sx, ey - sy], dtype=float); u /= np.linalg.norm(u)
            n = np.array([-u[1], u[0]])
            if abs(float(n @ a)) < 0.4:
                continue
            ns = float(n @ np.array([sx, sy]))
            d = float(np.median((ns - P @ n) / (n @ a)))
            dist = math.hypot(sx - c[0], sy - c[1])
            if lo <= d <= hi and (best is None or dist < best[1]):
                best = (d, dist)
        if best is None:
            return None
        return best[0], len(fwd), c, pose

    def _pix_line_vote(self, dm, pose, pix, *, blind=False) -> bool:
        """Voto del cajón buscando UNA LÍNEA con la dirección de la cinta, no la mediana de todo lo naranja.

        Corridas 110/113-117 (2026-11-20, de noche): la orilla de la base de una señal roja (H 6-8, fuera
        de LINE_CONE_HSV) entraba como cinta en la franja del voto y el tracker hasta la aceptaba como la
        línea; al estar más cerca que la cinta, el carro se creía más adelante -> cajón +130..+245 mm.
        La cinta es una línea recta de 20 mm con dirección conocida (el segmento del modelo) y el rumbo
        del BNO es bueno (salida 2026-11-21: 2 cm tras la S). Por cada rumbo de prueba (BNO ±N°) se lleva
        cada pixel al tapete, se mide su distancia d a lo largo del eje de la recta a la que esa cinta
        cruzaría, y se busca la ventana de ROUTE_FIX_PIX_LINE_W_MM con más pixeles. Gana el rumbo con la
        ventana más llena (la línea más nítida). Vale solo si esos pixeles cubren al menos
        ROUTE_FIX_PIX_LINE_SPAN_MM a lo largo de la cinta: el contorno de una señal (50 mm) no llega."""
        k = int(getattr(C, "ROUTE_FIX_LINE_LAG_FRAMES", 0))
        cur_h = pose[2]
        if len(self._pre_poses) > k:
            pose = self._pre_poses[-1 - k]
        turn = abs((cur_h - pose[2] + 180.0) % 360.0 - 180.0)
        if turn > float(getattr(C, "ROUTE_FIX_PIX_MAX_TURN_DEG", 3.0)):
            return False
        a = np.array(self.axis)
        h0 = math.radians(pose[2])
        if not blind and abs(math.sin(h0) * a[1] - math.cos(h0) * a[0]) > math.sin(math.radians(float(getattr(C, "ROUTE_FIX_PIX_MAX_ANG_DEG", 15.0)))):
            return False
        res = pix_line_delta(pix, pose, a, dm.direction, self._fwd_add(dm), blind=blind)
        if res is None:
            return False
        d, info = res
        if getattr(C, "ROUTE_FIX_PIX_AT_INICIO", False) and not self.fixed and not self._pix_inicio_vote_ok(d):
            return False
        accepted = self._line_vote_append(d, "linea")
        print(f"[FIXVOTE] linea d={d:+.0f} {info} pose=({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f})"
              f"{'' if accepted else ' rechazada por rango del cajón'}", flush=True)
        return accepted

    def _force_recta_prefers_tof(self, line_delta: float, peak: float, mass: float) -> bool:
        """En el forzado, pondera un pico firme frente a 1–2 votos de recta."""
        # Un pico de masa alta con pocas lecturas puede aparecer de golpe (A5 s1).
        gap = C.ROUTE_FIX_FORCE_RECTA_TOF_GAP_MM
        return (gap is not None
                and 1 <= len(self._line_vote_src) <= 2
                and all(src == "recta" for src in self._line_vote_src)
                and self.fix.n_inform >= 8
                and mass >= 0.75
                and abs(peak - line_delta) > gap)

    def _line_ok(self, d: float) -> bool:
        """La cinta no contradice a los ToF: en ±ROUTE_FIX_WIN_MM de su δ el histograma de los
        ToF no está más de ROUTE_FIX_LINE_TOF_LR (log) bajo su máximo. Corridas 100/101
        (2026-11-20, seed 23, mediodía): la cinta votó -565 cinco veces seguidas y decidió;
        los ToF daban ~-150 y ese δ quedaba ~e^-11..e^-25 abajo -> ruta a la isla."""
        lr = getattr(C, "ROUTE_FIX_LINE_TOF_LR", None)
        if lr is None or self.fix.n_inform < int(getattr(C, "ROUTE_FIX_LINE_TOF_MIN_INFORM", 3)):
            return True
        lp = self.fix.logp - self.fix.logp.max()
        sel = np.abs(self.fix.deltas - d) <= float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0))
        v = float(lp[sel].max()) if sel.any() else float(lp.min())
        ok = v >= -float(lr)
        if v < -3.0 and getattr(self, "_line_rej_d", None) != round(d):
            self._line_rej_d = round(d)
            pk, pm = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
            print(f"[ROUTE] cinta δ={d:+.0f} {'ok' if ok else 'rechazada'}: ToF logp {v:.1f} (pico {pk:+.0f} masa {pm:.2f}, "
                  f"{self.fix.n_inform} informativas)", flush=True)
        return ok

    @staticmethod
    def _fwd_add(dm) -> float:
        v = getattr(C, "ROUTE_FIX_FWD_ADD_MM", 0.0)
        return float(v.get(dm.direction, 0.0)) if isinstance(v, dict) else float(v)

    def _pix_vote(self, dm, pose, pix):
        k = int(getattr(C, "ROUTE_FIX_LINE_LAG_FRAMES", 0))
        cur_h = pose[2]
        if len(self._pre_poses) > k:
            pose = self._pre_poses[-1 - k]   # pose del momento de la imagen (latencia cámara->ACK)
        fwd = (float(C.ROBOT_BEV_Y) - pix[:, 1]) * C.MM_PER_PX + float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0)) + self._fwd_add(dm)
        lat = (pix[:, 0] - float(C.ROBOT_BEV_X)) * C.MM_PER_PX
        h = math.radians(pose[2])
        P = np.column_stack([pose[0] + fwd * math.sin(h) + lat * math.cos(h),
                             pose[1] + fwd * math.cos(h) - lat * math.sin(h)])
        c = P.mean(axis=0)
        a = np.array(self.axis)
        span = PARK_W_MAX - PARK_W_MIN
        # Holgura más allá del rango del reglamento (el δ final se recorta en _apply_fix). Con 150 la
        # cinta buena quedaba fuera y votaba la de otra esquina (corridas 100-102: SW a 9 cm daba
        # +166..+192 y la NE a 1.4 m -565 -> isla).
        mg = float(getattr(C, "ROUTE_FIX_LINE_RANGE_MARGIN_MM", 150.0))
        lo, hi = (-mg, span + mg) if dm.direction == "CW" else (-span - mg, mg)
        best = None
        for (sx, sy), (ex, ey) in orange_segments():
            u = np.array([ex - sx, ey - sy], dtype=float); u /= np.linalg.norm(u)
            n = np.array([-u[1], u[0]])
            if abs(n @ a) < 0.3:
                continue
            d = float((n @ np.array([sx, sy]) - n @ c) / (n @ a))
            dist = math.hypot(sx - c[0], sy - c[1])
            if lo <= d <= hi and (best is None or dist < best[2]):
                best = (n, float(n @ np.array([sx, sy])), dist, d)
        if best is None:
            return True
        n, ns, _, _ = best
        # Cinta casi paralela a la recta (|n·a| chico, CCW con la de 30°): un error
        # lateral de la pose se multiplica por |n_perp|/|n·a| (1.7 a 30°; gemelo s23
        # −190 mm). Ahí se queda el voto de la recta ajustada de siempre.
        self._pix_ok = abs(float(n @ a)) >= float(getattr(C, "ROUTE_FIX_PIX_MIN_NA", 0.7))
        if not self._pix_ok:
            return False
        # Solo con el carro casi alineado a la recta y sin girar (cámara y pose del mismo instante).
        turn = abs((cur_h - pose[2] + 180.0) % 360.0 - 180.0)
        if turn > float(getattr(C, "ROUTE_FIX_PIX_MAX_TURN_DEG", 3.0)):
            return True
        if abs(math.sin(h) * a[1] - math.cos(h) * a[0]) > math.sin(math.radians(float(getattr(C, "ROUTE_FIX_PIX_MAX_ANG_DEG", 15.0)))):
            return True
        na = abs(float(n @ a))
        d = (ns - P @ n) / (n @ a)
        d = d[(d >= lo) & (d <= hi)]
        if len(d) < int(getattr(C, "ROUTE_FIX_LINE_MIN_PIX", 25)):
            return True
        d_pix = float(np.median(d))
        ok_h = self._pix_blind_heading_ok(pose)
        if not ok_h:
            lim_al = getattr(C, "ROUTE_FIX_PIX_BLIND_MAX_HEADING_ALIGNED_DEG", None)
            cap_d = float(getattr(C, "ROUTE_FIX_PIX_BLIND_ALIGNED_MAX_D_MM", 150.0))
            if (lim_al is not None and na >= float(getattr(C, "ROUTE_FIX_PIX_MIN_NA", 0.7))
                    and abs(d_pix) <= cap_d):
                ok_h = self._pix_blind_heading_ok(pose, lim=lim_al)
        if not ok_h:
            return True
        self._line_vote_append(d_pix, "pix")
        print(f"[FIXVOTE] pix d={self._line_d[-1]:+.0f} n={len(d)} iqr={np.percentile(d, 75) - np.percentile(d, 25):.0f} "
              f"na={float(n @ a):.2f} c=({c[0]:.0f},{c[1]:.0f}) pose=({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f})", flush=True)
        return True

    def _cam_seat_ll(self, dm):
        """Log-verosimilitud de la cámara sobre la rejilla de δ del arranque: cada lata vista (cúmulo de pies en el
        marco previo al arranque) debe caer en un asiento legal al correr el marco δ a lo largo del eje del cajón.
        Las de la recta siguiente discriminan mucho (solo filas 400/600). Devuelve (ll, n_cúmulos)."""
        pts = []
        fr = list(dm._deferred or ())
        for i, (feet, p, vh, *_) in enumerate(fr):
            # 663: una roja vista girando (~150 deg/s) se embarraba 800 mm y salía como 2 latas. Cuadro con el rumbo
            # >3 deg distinto del vecino = giro: fuera.
            if any(abs((fr[j][2] - vh + 180.0) % 360.0 - 180.0) > 3.0 for j in (i - 1, i + 1) if 0 <= j < len(fr)):
                continue
            for x, y, _c, fwd, _l in feet_world(feet, p, vh):
                if fwd <= 1500.0 and abs(x) < OUTER_HALF_MM and abs(y) < OUTER_HALF_MM:
                    pts.append((x, y))
        cl = []
        for x, y in pts:
            for c in cl:
                if (c[0] / c[2] - x) ** 2 + (c[1] / c[2] - y) ** 2 <= 120.0 ** 2:
                    c[0] += x; c[1] += y; c[2] += 1
                    break
            else:
                cl.append([x, y, 1])
        cen = np.array([(c[0] / c[2], c[1] / c[2]) for c in cl if c[2] >= 4])
        if len(cen) == 0:
            return None, 0
        if getattr(self, "_seat_pts_key", None) != dm.parking:
            self._seat_pts = np.array([section_to_world(sec, h, w) for sec in SECTIONS_CW for seat, (h, w) in SEATS.items()
                                       if not (sec == dm.parking and seat in PARKING_FORBIDDEN_SEATS)])
            self._seat_pts_key = dm.parking
        ax, ay = self.axis
        D = self.fix.deltas
        P = cen[None, :, :] + D[:, None, None] * np.array([ax, ay])[None, None, :]
        d2 = ((P[:, :, None, :] - self._seat_pts[None, None, :, :]) ** 2).sum(-1).min(-1)
        return -np.minimum(d2 / (2.0 * 60.0 ** 2), 4.5).sum(1), len(cen)

    def _early_stable_tof(self, delta: float) -> bool:
        """Exige que dos lecturas informativas refuercen el mismo pico."""
        latest = self.fix.n_inform
        window = float(C.ROUTE_FIX_WIN_MM)
        for count, peak, mass in reversed(self._fix_hist):
            if abs(peak - delta) > window or mass < 0.65:
                break
            if latest - count >= 2:
                return True
        return False

    def _unique_prefix_seat_delta(self, dm, pose) -> float | None:
        """Ancla el avance con una señal seguida desde dos posiciones distintas."""
        frames = dm._deferred or ()
        # La fila interior es la única legal en la recta del cajón.
        row = [w for seat, (_, w) in SEATS.items() if seat not in PARKING_FORBIDDEN_SEATS]
        _, car_w = world_to_section(dm.parking, *pose[:2])
        direction = 1 if dm.direction == "CW" else -1
        observations = []
        for feet, camera_pose, heading, *_ in frames[-16:]:
            candidates = []
            for x, y, color, fwd, _ in feet_world(feet, camera_pose, heading):
                h, w = world_to_section(dm.parking, x, y)
                if abs(h - _ROW_H) <= SIGN_MM and 0 < direction * (w - car_w) and fwd <= 850.0:
                    candidates.append((w, color))
            if len(candidates) == 1:
                _, view_w = world_to_section(dm.parking, *camera_pose)
                observations.append((*candidates[0], view_w))
        if len(observations) < 5:
            return None
        ws, colors, views = zip(*observations)
        if len(set(colors)) != 1 or max(ws) - min(ws) > 45.0 or max(views) - min(views) < 45.0:
            return None
        w = float(np.median(ws))
        # Mantén las hipótesis próximas al límite como alternativas hasta
        # distinguirlas. Una diferencia de asiento desplaza el mapa 500 mm.
        lo = PARK_W_MIN - self.fix.w0_guess
        hi = PARK_W_MAX - self.fix.w0_guess
        # La odometría de la salida solo se PASA (patina a tope de volante): la lata puede caer detrás
        # del cajón más lejano legal (orillas360: W/T2 a +355 mm del rango, mapa vacío y choque).
        over = float(getattr(C, "ROUTE_FIX_SEAT_ODO_OVER_MM", 0.0) or 0.0)
        shifts = [seat_w - w for seat_w in row if lo - SIGN_MM <= seat_w - w <= hi + SIGN_MM + over]
        gap = getattr(C, "ROUTE_FIX_SEAT_PICK_LOGP", None)
        if len(shifts) == 2 and gap is not None and self.fix.n_inform >= 3:
            # Dos asientos posibles (uno solo por la holgura de odometría pasada): desempata la masa de los ToF
            # (gemelo s25855: -380 verdad -368 vs +114; sin esto el arranque llegaba ya girando y chocaba la T1).
            score = [float(np.max(self.fix.logp[np.abs(self.fix.deltas - d) <= SIGN_MM], initial=-np.inf)) for d in shifts]
            if max(score) - min(score) >= float(gap):
                shifts = [shifts[int(np.argmax(score))]]
        if len(shifts) != 1 or not lo <= shifts[0] <= hi + over:
            return None
        delta = shifts[0]
        if self._line_d and abs(delta - self._line_median()) > SIGN_MM:
            return None
        if self.fix.n_inform >= 3:
            near = np.abs(self.fix.deltas - delta) <= SIGN_MM
            if near.any() and np.max(self.fix.logp[near]) < self.fix.logp.max() - 3.0:
                return None
        print(f"[ROUTE] avance por asiento único: {delta:+.0f} mm", flush=True)
        return delta

    def _pillar_pair_delta(self, dm, delta: float, min_shift: float | None = None) -> float:
        """Contrasta el ajuste de la cinta con un par inequívoco de asientos."""
        ax, ay = self.axis
        step = 1 if dm.direction == "CW" else -1
        next_sec = SECTIONS_CW[(SECTIONS_CW.index(dm.parking) + step) % len(SECTIONS_CW)]
        seats = {
            (sec, seat): section_to_world(sec, h, w)
            for sec in (dm.parking, next_sec)
            for seat, (h, w) in SEATS.items()
            if sec != dm.parking or seat not in PARKING_FORBIDDEN_SEATS
        }
        votes: dict[tuple[str, str], list[float]] = {}
        for feet, pose, heading, *_ in dm._deferred or ():
            frame_votes: dict[tuple[str, str], list[float]] = {}
            for x, y, _, _, _ in feet_world(feet, pose, heading):
                for key, (sx, sy) in seats.items():
                    dx, dy = sx - x, sy - y
                    shift = dx * ax + dy * ay
                    if (abs(dx * ay - dy * ax) <= SIGN_MM
                            and PARK_W_MIN <= self.fix.w0_guess + shift <= PARK_W_MAX):
                        frame_votes.setdefault(key, []).append(shift)
            for key, values in frame_votes.items():
                # Dos pies en competencia no informan de este asiento.
                if len(values) == 1:
                    votes.setdefault(key, []).extend(values)

        shifts = {sec: [] for sec in (dm.parking, next_sec)}
        for (sec, _), values in votes.items():
            if len(values) >= 5:
                shifts[sec].append(float(np.median(values)))
        pairs = [(a + b) / 2 for a in shifts[dm.parking] for b in shifts[next_sec]
                 if abs(a - b) <= SIGN_MM]
        # La cinta conserva la prioridad para discrepancias pequeñas o pares ambiguos.
        if min_shift is None:
            min_shift = 3 * SIGN_MM
        if len(pairs) == 1 and abs(pairs[0] - delta) >= min_shift:
            print(f"[ROUTE] avance por par de pilares: {delta:+.0f} -> {pairs[0]:+.0f} mm", flush=True)
            return pairs[0]
        return delta

    def _fix_cam_resid(self, dm, delta_pose: float, cr: dict) -> float | None:
        """Residuo de las latas vistas antes del arranque contra su asiento único, a lo largo del eje del cajón."""
        ax, ay = self.axis
        fr = list(dm._deferred or ())
        if getattr(self, "_seat_pts_key", None) != dm.parking:
            self._seat_pts = np.array([section_to_world(sec, h, w) for sec in SECTIONS_CW for seat, (h, w) in SEATS.items()
                                       if not (sec == dm.parking and seat in PARKING_FORBIDDEN_SEATS)])
            self._seat_pts_key = dm.parking
        b0 = float(getattr(C, "LOC_CAM_FWD_BIAS_MM", 0.0)); b1 = float(getattr(C, "LOC_CAM_FWD_BIAS_K", 0.0))
        res = []
        for i, (feet, p, vh, *_) in enumerate(fr):
            if any(abs((fr[j][2] - vh + 180.0) % 360.0 - 180.0) > 3.0 for j in (i - 1, i + 1) if 0 <= j < len(fr)):
                continue   # cuadro girando: el pie se embarra
            px, py = p[0] + delta_pose * ax, p[1] + delta_pose * ay
            fx, fy = math.sin(math.radians(vh)), math.cos(math.radians(vh))
            for x, y, _c, fwd, _l in feet_world(feet, (px, py), vh):
                if not 250.0 <= fwd <= 900.0:
                    continue
                k = -(b0 + b1 * fwd)   # el pie de cerca sale corto (mismo sesgo que CAMLOC)
                x, y = x + k * fx, y + k * fy
                d = np.hypot(self._seat_pts[:, 0] - x, self._seat_pts[:, 1] - y)
                o = np.argsort(d)
                if d[o[0]] > 250.0 or (len(o) > 1 and d[o[1]] < d[o[0]] + 150.0):
                    continue
                sx, sy = self._seat_pts[o[0]]
                if abs((sx - x) * ay - (sy - y) * ax) > 80.0:
                    continue
                res.append((sx - x) * ax + (sy - y) * ay)
        if len(res) < int(cr.get("min_n", 8)):
            return None
        med = float(np.median(res))
        iqr = float(np.percentile(res, 75) - np.percentile(res, 25))
        ok = iqr <= float(cr.get("iqr", 60.0)) and float(cr.get("min", 60.0)) <= abs(med) <= float(cr.get("max", 250.0))
        print(f"[FIXCAM] n={len(res)} med={med:+.0f} iqr={iqr:.0f} {'aplica' if ok else 'no'}", flush=True)
        return med if ok else None

    def _apply_fix(self, dm, ack, delta: float, forced: bool, park_bias: float = 0.0):
        """Avance resuelto: corre la pose, vota lo guardado y repasa las vistas."""
        # w0 fuera de [PARK_W_MIN, PARK_W_MAX] no existe en el reglamento (corrida 99: 1820 con máx 1696).
        lo, hi = PARK_W_MIN - self.fix.w0_guess, PARK_W_MAX - self.fix.w0_guess
        delta_raw = float(delta)
        delta = float(min(max(delta_raw, lo), hi))   # δ del cajón (dónde está la madera)
        # δ de la pose: lo que midió la cinta es dónde está el CARRO, no el cajón. Recortarlo al rango del cajón
        # tiraba el error de la odometría de la salida (CCW con el cajón supuesto en el máximo: δ=+0 siempre con la
        # cinta votando +38..+102; la isla corregía 137-175 mm en la esquina 1 en las 6 runs del 2026-11-23).
        pm = getattr(C, "ROUTE_FIX_POSE_MARGIN_MM", None)
        delta_pose = delta if pm is None else float(min(max(delta_raw, lo - float(pm)), hi + float(pm)))
        if forced and self._cw_line_overshoot(dm, delta_raw):
            # Fin de recta sin confirmación azul: arranca desde el extremo
            # físico. Una azul tardía aún puede corregir la pose con _post_blue.
            delta_pose = delta
        ax, ay = self.axis
        cr = getattr(C, "ROUTE_FIX_CAM_RESID", None)
        if cr and len(self._line_d) < 3:
            corr = self._fix_cam_resid(dm, delta_pose, cr)
            if corr is not None:
                delta_pose += corr
        dx, dy = delta_pose * ax, delta_pose * ay
        mass = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))[1]
        self.shift = float(delta_pose)
        self.fixed = True
        self.fix.fixed = float(delta_pose)
        self.loc.shift(dx, dy)
        if C.ROUTE_FIX_EARLY_GEOMETRIC_LINE and getattr(self, "_tf_prev", None) is not None:
            # La rampa filtra innovaciones físicas. El cambio de marco se
            # aplica también a su estado para que RTE y la pose coincidan.
            tx, ty, th, stamp = self._tf_prev
            self._tf_prev = (tx + dx, ty + dy, th, stamp)
        # El δ corre la POSE (lo que ve la cinta = dónde está el carro), pero la odometría de la salida
        # del cajón se pasa siempre lo mismo: en CCW ~+86 mm (131/126/128 medidos 86/83/88). Ese error
        # no es del cajón: sin esto el cajón quedaba ~9 cm corrido y el carro chocaba al estacionar (133).
        adj = getattr(C, "ROUTE_FIX_PARK_ADJ_MM", 0.0)
        adj = float(adj.get(dm.direction, 0.0)) if isinstance(adj, dict) else float(adj)
        adj += park_bias
        self.park_w = float(min(max(self.fix.w0_guess + delta + adj, PARK_W_MIN), PARK_W_MAX))
        dm.park_w = self.park_w
        n = dm.replay_deferred(dx, dy)
        pose = self.loc.pose()
        self._sync_map(dm, ack, pose)
        if bool(getattr(C, "ROUTE_LAP1", True)):
            for px, py, ph in self._pre_poses:
                conf, empty = self._resolved(dm)
                self._update_views(conf, empty, (px + dx, py + dy, ph))
        self._pre_poses = []
        how = f"FORZADO masa {mass:.2f}" if forced else f"masa {mass:.2f}"
        how += f" frontal ignorado {getattr(self.fix, 'n_front_skip', 0)}"
        if getattr(C, "ROUTE_FIX_LINE", None):
            how += f" línea n={len(self._line_d)}"
        print(f"[ROUTE] arranque: cajón en w0={self.park_w:.0f} (δ={delta:+.0f} mm, crudo {delta_raw:+.0f}, pose {delta_pose:+.0f}, ajuste {adj:+.0f}, {how}) tras "
              f"{self.fix.n_frames} lecturas ({self.fix.n_inform} informativas); "
              f"{n} frames de cámara votados", flush=True)
        if self._prueba_cajon:
            ld = ", ".join(f"{d:+.0f}" for d in self._line_d)
            est_d, est_m = self.fix.estimate(float(getattr(C, "ROUTE_FIX_WIN_MM", 20.0)))
            print(f"[PRUEBA] cajón: supuesto w0={self.fix.w0_guess:.0f}  δ={delta:+.0f}  "
                  f"forzado={forced}  sonar pico={est_d} masa={est_m:.2f} media={self.fix.mean():+.0f}  "
                  f"votos línea=[{ld}]  pose x={pose[0]:.0f} y={pose[1]:.0f} rumbo={pose[2]:.1f}", flush=True)
        return pose

    def _prefix_extras(self, dm, pose):
        """Recta del cajón sin el avance: en su fila interior puede quedar UNA
        señal adelante del carro (X1 o la T del final; la fila exterior está
        prohibida). Se planea con lo que la cámara ve relativo al carro: la
        señal con color (>=2 votos) donde se vio; si no hay, la fila entera
        adelante como cerca sin lado (la ruta no la cruza hasta saber)."""
        buf = dm._deferred or []
        cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
        for feet, p, vh, _oy, _sec, _tc, _st in buf[self._def_seen:]:
            for wx, wy, color, fwd, lat in feet_world(feet, p, vh):
                h, w = world_to_section(dm.parking, wx, wy)
                if abs(h - _ROW_H) <= _ROW_BAND_MM:
                    self._pre_dets.append((w, color, math.hypot(fwd - cam, lat)))
        self._def_seen = len(buf)
        sgn = 1.0 if dm.direction == "CW" else -1.0
        _h, w_car = world_to_section(dm.parking, pose[0], pose[1])
        ahead = sorted(d for d in self._pre_dets if (d[0] - w_car) * sgn > 0.0)
        clusters: list[list] = []
        for d in ahead:
            if clusters and d[0] - clusters[-1][-1][0] <= _CLUSTER_GAP_MM:
                clusters[-1].append(d)
            else:
                clusters.append([d])
        nmin = int(getattr(C, "ROUTE_PROVISIONAL_VOTES", 2))
        if clusters:
            best = max(clusters, key=len)
            r = sum(1 for d in best if d[1] == "Red")
            g = len(best) - r
            col = ("Red" if r >= nmin and r >= g + 1 else
                   "Green" if g >= nmin and g >= r + 1 else None)
            if col is not None:
                wts = [1.0 / (100.0 + d[2]) for d in best]
                wm = sum(d[0] * wt for d, wt in zip(best, wts)) / sum(wts)
                x, y = section_to_world(dm.parking, _ROW_H, wm)
                if self.fix is not None:
                    self.fix.set_car_signs([(x, y)])     # vista: se mueve con el carro
                return [(x, y, col)], ("senal", col, int(round(wm / 50.0)))
        if self._fence is None:
            front = w_car + sgn * RR._FRONT_MM
            end = 2025.0 if sgn > 0 else 975.0
            w = front + sgn * 250.0
            pts = []
            while (end - w) * sgn >= 0.0:
                pts.append((*section_to_world(dm.parking, _ROW_H, w), None))
                w += sgn * _FENCE_STEP_MM
            self._fence = pts
        return list(self._fence), ("cerca", len(self._fence))

    def _prov1_ok(self, k, v, pose, direction) -> bool:
        """Vuelta 1: un solo voto (de un color, 0 del otro) en la recta actual o la siguiente y a < ROUTE_PROV1_AHEAD_MM
        adelante, solo por ROUTE_PROV1_HOLD_FRAMES cuadros, ya es provisional. orillas680: W/T2 roja con 1 voto a 995 mm en S; sin 2 votos la ruta no la esquivó,
        se confirmó a 481 mm saliendo de la esquina y el cambio de lado ya no cupo."""
        lim = getattr(C, "ROUTE_PROV1_AHEAD_MM", None)
        if (lim is None or not v or pose is None or direction is None
                or float(getattr(self, "_tc_max", 0) or 0) >= 4):
            return False
        r, g = v.get("Red", 0), v.get("Green", 0)
        if (r >= 1) == (g >= 1):
            return False
        cur = self._section_at(direction, *pose)
        if cur is None:
            return False
        order = RR._order(direction, cur)
        if k[0] not in order[:2]:
            return False
        sx, sy = section_to_world(k[0], *SEATS[k[1]])
        hr = math.radians(pose[2])
        dx, dy = sx - pose[0], sy - pose[1]
        t0 = self.__dict__.setdefault("_prov1_t0", {})
        if not (dx * math.sin(hr) + dy * math.cos(hr) > 0.0 and math.hypot(dx, dy) < float(lim)):
            t0.pop(k, None)
            return False
        # Solo si el voto se queda solo: casi siempre el 2o llega al cuadro siguiente (gemelo) y adelantar
        # un cuadro solo movía los replanes.
        return self._step_frame - t0.setdefault(k, self._step_frame) >= int(getattr(C, "ROUTE_PROV1_HOLD_FRAMES", 5))

    @staticmethod
    def _section_at(direction, x, y, hd):
        """Recta donde está el carro según la pose (en la esquina, la de su rumbo)."""
        from .wro_field import _heading
        best = None
        for sec in SECTIONS_CW:
            s = RR._sec(sec, direction)
            u, d = s.frame(x, y)
            if not (-100.0 <= u <= 3100.0 and -100.0 <= d <= 1100.0):
                continue
            err = abs((hd - _heading(sec, direction) + 180.0) % 360.0 - 180.0)
            if best is None or err < best[0]:
                best = (err, sec)
        return None if best is None else best[1]

    def _map_heading_lead(self, hd: float) -> float:
        """Grados que se adelanta el rumbo con que el mapa proyecta lo que ve. La pose cambia solo con cada ACK
        (~10 Hz) y el cuadro es más nuevo: 932-941, 434 votos, error angular = -0.11 s x tasa de giro
        (recto 0.2°, girando a >80°/s 15°; 936 nunca asentó E/X1 a d 170-243, 938 no confirmó N/T4 en la vuelta 1)."""
        lead_s = float(getattr(C, "ROUTE_MAP_HEADING_LEAD_S", 0.0) or 0.0)
        if lead_s <= 0.0:
            return 0.0
        now = time.monotonic()
        prev = getattr(self, "_map_h_prev", None)
        if prev is None or now - prev[0] > 0.3:
            self._map_rate = 0.0
            self._map_h_prev = (now, hd)
        elif hd != prev[1]:
            dh = ((hd - prev[1] + 180.0) % 360.0) - 180.0
            self._map_rate = max(-250.0, min(250.0, dh / max(0.02, now - prev[0])))
            self._map_h_prev = (now, hd)
        return self._map_rate * lead_s

    def _sync_map(self, dm, ack, pose) -> None:
        """El mapa digital proyecta lo que ve con SU pose (odometría sin corregir
        en modo ruta) y con la recta del conteo de giros del ESP: con la deriva
        movía latas confirmadas de fila (semilla 46: W/T2 -> W/T4, choque en la
        vuelta 3). Se le pone la pose del localizador y la recta según la pose."""
        from .localizer import _ack_num
        from .wro_field import _heading
        yaw = _ack_num(ack, "yaw") if ack else None
        if yaw is None or dm._odom_last is None:
            return
        x, y, hd = pose
        dm._pose_fix = (x - dm._dr_xy[0], y - dm._dr_xy[1])
        dm.pose_xy = (x, y)
        h0 = _heading(dm.parking, dm.direction)
        dm._yaw_fix = ((hd - h0 + yaw + 180.0) % 360.0) - 180.0
        dm._view_heading = (hd + self._map_heading_lead(hd)) % 360.0
        dm.heading = hd
        if getattr(C, "ROUTE_MAP_SECTION_FROM_POSE", False):
            sec = self._section_at(dm.direction, x, y, hd)
            if sec is not None and not dm.in_stall:
                dm.section = sec

    @staticmethod
    def _init_pose(dm, ack):
        """Pose del carro para el ACK actual con la transformación odometría -> tapete
        del mapa digital. La pose del mapa puede ser de un ACK de 1-2 frames antes:
        girando (~50 °/s al salir del cajón) eso eran ~3.6° de rumbo que el EKF no
        recuperaba (semilla 3, isla)."""
        from .localizer import _ack_num
        from .wro_field import _heading
        if not ack or dm._odom_last is None:
            return None
        px, py, yaw = _ack_num(ack, "px"), _ack_num(ack, "py"), _ack_num(ack, "yaw")
        if px is None or py is None or yaw is None:
            return None
        th = _heading(dm.parking, dm.direction) + float(dm._yaw_fix)
        r = math.radians(th)
        fx, fy, lx, ly = math.sin(r), math.cos(r), -math.cos(r), math.sin(r)
        p0x, p0y = dm._odom_last
        tx = dm.pose_xy[0] - (p0x * fx + p0y * lx)
        ty = dm.pose_xy[1] - (p0x * fy + p0y * ly)
        return tx + px * fx + py * lx, ty + px * fy + py * ly, (th - yaw) % 360.0

    @staticmethod
    def _row_ghost_outward(planned, confirmed, pose):
        """Hipótesis próxima de fila mientras el carro gira hacia su pared."""
        x, y, heading = pose
        hd = math.radians(heading)
        fx, fy = math.sin(hd), math.cos(hd)
        min_outward = OUTER_HALF_MM * math.sin(math.radians(20))
        confirmed_cols = {(sec, _COL[seat], col) for (sec, seat), col in confirmed.items()}
        for (sec, seat), col in planned.items():
            if (sec, seat) in confirmed or (sec, _COL[seat], col) not in confirmed_cols:
                continue
            wx, wy = section_to_world(sec, 0, OUTER_HALF_MM)
            sx, sy = section_to_world(sec, *SEATS[seat])
            if fx * wx + fy * wy > min_outward and math.hypot(x - sx, y - sy) < 750:
                return True
        return False

    def _cap_interrupted_upload(self, previous, loading, od, slow):
        if (loading and od is not None and previous is not None and previous is not self.route
                and previous.report["wall_mm"] < 150 and self.route.report["wall_mm"] < 150):
            # Dos trazas estrechas se reemplazan antes de que llegue RTE.
            # Sostener el tope durante la transición aunque llegue otro plan.
            self._narrow_upload_until_od = od + 350
        if od is not None and od < getattr(self, "_narrow_upload_until_od", -1):
            self.rv = slow if self.rv is None else min(self.rv, slow)

    def _run_plan(self, *args, **kwargs) -> None:
        self._job_out, self._job_conf, self._job_unknown = self._solve_plan(*args, **kwargs)

    @staticmethod
    def _solve_plan(direction, conf, parking, unknown, anchor, lock, park_w, extra, hug, *, fb, tc, stale=(), fallback=None,
                    fb_prov=None):
        if (getattr(C, "ROUTE_L1_GAP", False) and unknown and 1.0 <= float(tc or 0) < 4.0
                and extra is None and hug is None):
            # Vuelta 1 reactiva (sin DP): centro del carril + punto medio señal-pared en cada señal conocida. La salida
            # (tc0) no se toca. Si la huella no cabe, la DP de siempre.
            route = RR.plan_gap(direction, conf, parking, prm=_prm_for(unknown, tc), lock=lock,
                                anchor=anchor if anchor is not None else fallback, park_w=park_w)
            if route is not None:
                return route, conf, unknown
            print("[ROUTE] gap no cabe: DP", flush=True)
        tries = [(conf, unknown)]
        if fb is not None and getattr(C, "ROUTE_GHOST_FALLBACK", False):
            tries.append(fb)
        if fb_prov is not None:
            tries.append(fb_prov)
        for n_try, (seats, unk) in enumerate(tries):
            route = RR.plan(direction, seats, parking, prm=_prm_for(unk, tc), unknown=unk, anchor=anchor,
                            lock=lock, park_w=park_w, extra=extra, hug=hug, fallback_anchor=fallback)
            if route.report.get("feasible"):
                if fb_prov is not None and (seats, unk) is fb_prov and n_try > 0:
                    drop = sorted(set(conf) - set(seats))
                    print("[ROUTE] infactible con provisionales: se planea sin " + " ".join(f"{s}/{o}" for s, o in drop), flush=True)
                break   # con fantasmas infactible (dos filas de la misma columna pegadas): se planea sin ellos
        stale_seats = stale.intersection(seats) if stale else set()
        if stale_seats and not route.report.get("feasible"):
            # La otra hipótesis tenía color solo por el mapa congelado. Dar
            # prioridad a las señales vigentes si esto recupera una solución.
            seen = {k: v for k, v in seats.items() if k not in stale_seats}
            alternate = RR.plan(direction, seen, parking, prm=_prm_for(unk, tc),
                                unknown=unk, anchor=anchor, lock=lock, park_w=park_w, extra=extra, hug=hug,
                                fallback_anchor=fallback)
            if alternate.report.get("feasible"):
                return alternate, seen, unk
        return route, seats, unk

    def _adopt(self, route, key, conf, unknown, empty, dm, shift: float = 0.0, hold: bool = False) -> None:
        # orillas434: S/X1R mal votado en el giro 1 + fantasmas -> 13 planes seguidos infactibles; cada uno se
        # adoptaba y la DP sin salida devolvía un anillo pegado a la isla (±600) que no esquiva nada. Con una
        # ruta factible en mano se sigue esa; el key se guarda para no replanear igual cada frame.
        if (getattr(C, "ROUTE_KEEP_FEASIBLE", True) and not route.report.get("feasible")
                and self.route is not None and self.route.report.get("feasible")):
            self._rejected_key = key
            self.n_rejected = getattr(self, "n_rejected", 0) + 1
            print(f"[ROUTE] plan infactible #{self.n_rejected} descartado, sigo la ruta factible "
                  f"(señales={sorted(f'{s}/{i}{c[0]}' for (s, i), c in conf.items())})")
            return
        prev = getattr(self, "_conf_prev", None) or {}
        self._new_sign = any(prev.get(k) != v for k, v in conf.items())   # la ruta nueva trae una señal (o color) que la anterior no
        self._conf_prev = dict(conf)
        self.route = route
        self.route_shift = shift
        self.follower = RR.RouteFollower(route, float(getattr(C, "ROUTE_LOOKAHEAD_MM", 200.0)))
        self.key = key
        self.n_plans += 1
        self._plan_frame = self._step_frame + 1  # la siguiente llamada ya encuentra la ruta adoptada
        self.upload = self._upload_lines(route, float(getattr(C, "ROUTE_UPLOAD_STEP_MM", 40.0)))
        self._upload_full = list(self.upload)
        self._rte_n = None
        self.upload_shift = shift
        self.hold = hold
        self.loc.set_map(conf, unknown, dm.parking, self.park_w)
        rep = route.report
        print(f"[ROUTE] plan#{self.n_plans} {dm.direction} park={dm.parking}@{self.park_w:.0f}"
              f"{'' if self.fixed else ' (supuesto)'}{' ALTO' if hold else ''} conf={len(conf)} "
              f"vacios={len(empty)} desconocidos={len(unknown)} feasible={rep.get('feasible')} "
              f"sign={rep.get('sign_mm', 0):.0f} wall={rep.get('wall_mm', 0):.0f} "
              f"isla={rep.get('island_mm', 0):.0f} Rmin={rep.get('r_min_mm', 0):.0f} "
              f"L={route.length_mm:.0f} {rep.get('solve_ms', 0):.0f}ms cont={rep.get('continuidad', '?')}{' GAP' if rep.get('gap') else ''} "
              f"señales=[{' '.join(f'{sc}/{sd}{str(col)[0]}' for (sc, sd), col in sorted(conf.items()))}]", flush=True)

    def _late_dodge_update(self, late) -> None:
        """ld=1 mientras haya un asiento confirmado tarde sin pasar y el carro esté lejos de la ruta nueva.
        orillas828 (W/T2 rojo a 506 mm, CW): a 250 mm de la ruta el pure pursuit del ESP pidió ~29° de 53°; pasó a 84 mm
        de la lata. Histéresis: entra a |cte| >= ROUTE_LATE_DODGE_CTE_MM, sale a la mitad."""
        on = float(getattr(C, "ROUTE_LATE_DODGE_CTE_MM", 0.0) or 0.0)
        prev = self.late_dodge
        cte = abs(float(self.follower.cte)) if self.follower is not None else 0.0
        if on <= 0.0 or not late:
            self.late_dodge = False
        elif not prev:
            self.late_dodge = cte >= on
        else:
            self.late_dodge = cte >= 0.5 * on
        if self.late_dodge != prev:
            seats = ",".join(f"{k[0]}/{k[1]}" for k in late) if late else "-"
            print(f"[ROUTE] esquive tardío {'ON' if self.late_dodge else 'OFF'} cte={cte:.0f} "
                  f"rueda Pi {self.pi_wheel:+.0f}° asientos={seats}", flush=True)

    def _track_late_conf(self, conf, pose, lap1, parking=None) -> None:
        """Asientos confirmados (o cambiados de color) ya cerca adelante: la ruta tiene que cruzar tarde.
        orillas545: el verde 50 de E/T1 no se ve en la esquina S->E, se declaró a ~600 mm y al quedar conocido el
        tope de "sin ver" se soltó; cruzó enfrente del cubo a pw 145-158 y pasó rozando. Quedan hasta pasarlos."""
        late_mm = getattr(C, "ROUTE_LATE_CONF_MM", None)
        prev = getattr(self, "_conf_prev", None)
        self._conf_prev = dict(conf)
        if not hasattr(self, "_late"):
            self._late = set()
        if late_mm is None or not lap1 or pose is None:
            self._late.clear()
            return
        x0, y0, h0 = pose
        hr = math.radians(h0)
        fx, fy = math.sin(hr), math.cos(hr)
        cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
        cx, cy = x0 + fx * cam, y0 + fy * cam
        if prev is not None:
            for k, col in conf.items():
                if prev.get(k) == col:
                    continue
                pk = getattr(self, "_pre_key", None)
                if (getattr(C, "ROUTE_LATE_CONF_PRE_SEEN", False) and k[0] == parking
                        and pk is not None and pk[0] == "senal" and pk[1] == col):
                    continue   # orillas654: la señal de la recta del cajón ya se esquivaba desde el arranque (prefijo)
                sx, sy = section_to_world(k[0], *SEATS[k[1]])
                if (sx - cx) * fx + (sy - cy) * fy > -100.0 and math.hypot(sx - cx, sy - cy) <= float(late_mm):
                    self._late.add(k)
                    print(f"[ROUTE] {k[0]}/{k[1]} {col} confirmado tarde ({math.hypot(sx - cx, sy - cy):.0f} mm): "
                          f"tope {getattr(C, 'ROUTE_LATE_CONF_PWM', None)} hasta pasarlo", flush=True)
        for k in list(self._late):
            sx, sy = section_to_world(k[0], *SEATS[k[1]])
            if k not in conf or (sx - cx) * fx + (sy - cy) * fy < -150.0:
                self._late.discard(k)

    def _far_route_cap(self, x, y, est) -> None:
        """Carro lejos de la ruta vigente: tope de PWM hasta alcanzarla.
        orillas748: S/T2R se confirmó a 711 mm saliendo de la esquina por el carril de adentro; la ruta nueva quedó
        570-660 mm a un lado, se soltó el tope de "sin ver" y el carro aceleró (pw 227) cruzando hacia ella: rozó
        el rojo a 17 mm. 730-742 tienen 1-3 episodios así por corrida (cte 220-630 mm, 0.3-4 s), casi todos en tc 1."""
        far_mm = getattr(C, "ROUTE_FAR_MM", None)
        r = self.route
        if est is None:
            est = getattr(self, "_far_est", None)   # cuadro sin ACK: el último estado (orillas755: el tope parpadeaba)
        self._far_est = est
        if far_mm is None or r is None or est != "S":
            self._far_on = None
            return
        d = float(np.min(np.hypot(r.x - x, r.y - y)))
        on = getattr(self, "_far_on", None)
        now = time.monotonic()
        if on is None and d > float(far_mm):
            self._far_on = on = [now, d, d]
            print(f"[ROUTE] lejos de la ruta: {d:.0f} mm en tc {getattr(self, '_tc_max', 0)}, "
                  f"tope {getattr(C, 'ROUTE_FAR_PWM', None)} hasta alcanzarla", flush=True)
        elif on is not None:
            on[2] = max(on[2], d)
            if d < float(getattr(C, "ROUTE_FAR_RELEASE_MM", 100.0)):
                print(f"[ROUTE] alcanzó la ruta: {now - on[0]:.2f} s, máx {on[2]:.0f} mm", flush=True)
                self._far_on = on = None
        pwm = getattr(C, "ROUTE_FAR_PWM", None)
        if on is not None and pwm is not None:
            self.rv = int(pwm) if self.rv is None else min(self.rv, int(pwm))
            self._rvt("lejos")

    def _rvt(self, label) -> None:
        """Registra qué tope dejó el rv más bajo en este cuadro (diagnóstico de velocidad)."""
        rv = self.rv
        if rv is not None and (getattr(self, "_rv_prev", None) is None or rv < self._rv_prev):
            self._rv_src = label
            self._rv_prev = rv

    def _rv_account(self, tc) -> None:
        """Tiempo por tope dominante; al cambiar de esquina imprime [RVSRC] con el reparto del tramo."""
        now = time.monotonic()
        last = getattr(self, "_rv_t", None)
        self._rv_t = now
        src = self._rv_src or ("libre" if self.rv is None else "?")
        acc = getattr(self, "_rv_acc", None)
        if acc is None:
            acc = self._rv_acc = {}
        if last is not None and now - last < 0.5:
            a = acc.setdefault(src, [0.0, 0.0])
            a[0] += now - last
            a[1] += (now - last) * (255 if self.rv is None else float(self.rv))
        t = None if tc is None else int(tc)
        if t != getattr(self, "_rv_tc", None):
            if acc and getattr(self, "_rv_tc", None) is not None:
                tot = sum(v[0] for v in acc.values())
                parts = " ".join(f"{k}={v[0]:.1f}s/pw{v[1] / max(v[0], 1e-6):.0f}"
                                 for k, v in sorted(acc.items(), key=lambda kv: -kv[1][0]))
                print(f"[RVSRC] tc={self._rv_tc} {tot:.1f}s {parts}", flush=True)
            self._rv_acc = {}
            self._rv_tc = t

    def _corr_cap(self, x, y, hd, wheel, est, tc) -> None:
        """Tope mientras la rueda corrige fuerte: |rueda - rueda de la curvatura de la ruta| > ROUTE_CORR_EXCESS_DEG.
        La curvatura se promedia entre el punto más cercano y el de mira. Se sostiene ROUTE_CORR_HOLD_S (orillas774)."""
        exc = getattr(C, "ROUTE_CORR_EXCESS_DEG", None)
        r = self.route
        if exc is None or r is None or self.follower is None or est != "S" or tc is None or float(tc) < 1.0:
            self._corr_on = None
            return
        n = len(r.x)
        step = r.length_mm / n
        i = max(self.follower.i, 0)
        idx = (i + np.arange(int(round(self.follower.L / step)) + 1)) % n
        w_route = math.degrees(math.atan(float(C.WHEELBASE_MM) * float(np.mean(r.kappa[idx]))))
        e = abs(float(wheel) - w_route)
        rmax = getattr(C, "ROUTE_CORR_ROUTE_MAX_DEG", None)
        if rmax is not None and abs(w_route) > float(rmax):
            e = 0.0   # en curva la rueda del PP se adelanta a la curvatura: no es corrección (780-782: ~100 topes por run)
        cmin = getattr(C, "ROUTE_CORR_CTE_MIN_MM", None)
        if cmin is not None and abs(float(self.follower.cte)) <= float(cmin):
            e = 0.0   # rueda fuerte con cte chico = retardo de dirección, no desvío (RVSRC 1111-1121)
        now = time.monotonic()
        on = getattr(self, "_corr_on", None)
        if e > float(exc):
            if on is None:
                print(f"[ROUTE] corrección fuerte: rueda {wheel:+.0f}° vs ruta {w_route:+.0f}° (cte {self.follower.cte:+.0f}) "
                      f"en tc {tc:.0f}, tope {getattr(C, 'ROUTE_CORR_PWM', None)}", flush=True)
                on = self._corr_on = [now, now, e]
            on[1] = now
            on[2] = max(on[2], e)
        elif on is not None and now - on[1] > float(getattr(C, "ROUTE_CORR_HOLD_S", 0.6)):
            print(f"[ROUTE] corrección terminada: {now - on[0]:.2f} s, máx {on[2]:.0f}°", flush=True)
            self._corr_on = on = None
        pwm = getattr(C, "ROUTE_CORR_PWM", None)
        if on is not None and pwm is not None:
            self.rv = int(pwm) if self.rv is None else min(self.rv, int(pwm))
            self._rvt("correccion")

    def _late_clear(self, k) -> bool:
        """Confirmado tarde ya resuelto: el ESP sigue la ruta nueva y ésta libra la señal con holgura + |cte|.
        orillas621-638: el tope 100 "hasta pasarlo" duraba 2-3 s (~200 mm/s) aunque la ruta ya la esquivaba."""
        r = self.route
        if (r is None or self.follower is None or self.esp_route is not r or self.upload
                or self._rte_n is not None or not r.report.get("feasible")):
            return False
        cte_ok = getattr(C, "ROUTE_LATE_CONF_RELEASE_CTE_MM", None)
        if cte_ok is not None and abs(self.follower.cte) < float(cte_ok):
            # orillas748/749: el tope "hasta pasarlo" duraba 2.2-3.6 s a ~0.3 m/s (749: 4 veces en la vuelta 1, ~11 s).
            # La ruta nueva ya trae la señal con su lado; con el carro encima, el perfil (curvatura, señales) manda, y si
            # se separa de la ruta lo agarra ROUTE_FAR_MM.
            return True
        xy = section_to_world(k[0], *SEATS[k[1]])
        gap = RR._rect_dist_pose(*xy, r.x, r.y, np.radians(r.heading_deg)).min()
        return gap > SIGN_MM / math.sqrt(2.0) + float(C.ROUTE_CORNER_EXIT_CLEAR_MM) + abs(self.follower.cte)

    def _speed(self, unknown, pose) -> int | None:
        """PWM máximo según lo que falta por ver.

        Distancia a cada asiento sin resolver = la menor entre (a) sobre la
        ruta, si la ruta pasa a < 260 mm, y (b) en línea recta desde la cámara
        si está adelante: al confirmarse puede cambiar de lado la ruta aunque
        hoy pase lejos (semilla 9: rojo N/T4 confirmado a 540 mm, a toda
        velocidad, sin alcanzar a cruzar).
        """
        if not unknown:
            return None
        r = self.route
        n = len(r.x)
        step = r.length_mm / n
        i0 = self.follower.i
        horizon = int(1600.0 / step)
        idx = (i0 + np.arange(horizon)) % n
        px, py = r.x[idx], r.y[idx]
        x, y, hd = pose
        h = math.radians(hd)
        fx, fy = math.sin(h), math.cos(h)
        cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
        cx, cy = x + fx * cam, y + fy * cam
        best = None          # el más cercano
        best_vis = None      # el más cercano que la cámara está viendo ahora
        wall = None          # el más cercano de la fila exterior que la ruta pasa por el lado de la pared
        vis_only = getattr(C, "ROUTE_UNSEEN_VIS_ONLY", False) and float(getattr(self, "_tc_max", 0) or 0) >= 1   # salida (tc0) no se toca
        if vis_only:
            # Reales CW 1115/1117/1118: la recta S quedaba sin ver detrás de la esquina E->S y el tope corría 2-3 s en la
            # recta E (y por toda la S): solo frena un asiento que la cámara podría ver ya, o uno más cerca que la
            # distancia para esquivarlo al lado contrario a la velocidad mandada (v·t_lat + v·sqrt(2·dy/a_lat)).
            # velocidad medida con la pose (>= 0.1 s de ventana; el gemelo parcha time.monotonic al reloj simulado)
            now = time.monotonic()
            prev = getattr(self, "_uv_prev", None)
            if prev is None or now - prev[0] > 0.5:
                self._uv_prev, self._uv_v = (now, x, y), getattr(self, "_uv_v", 0.0)
            elif now - prev[0] >= 0.1:
                self._uv_v = math.hypot(x - prev[1], y - prev[2]) / (now - prev[0])
                self._uv_prev = (now, x, y)
            v_cmd = self._uv_v
            d_feas = v_cmd * float(getattr(C, "ROUTE_UNSEEN_T_LAT_S", 0.30)) + v_cmd * math.sqrt(
                2.0 * float(getattr(C, "ROUTE_UNSEEN_DY_MM", 380.0)) / float(getattr(C, "ROUTE_UNSEEN_A_LAT", 1500.0)))
            tan_h = math.tan(math.radians(float(C.CAMERA_HFOV_DEG) / 2.0))
            rng = float(getattr(C, "ROUTE_UNSEEN_VIS_RANGE_MM", 1300.0))
        for sec, seat in unknown:
            sx, sy = section_to_world(sec, *SEATS[seat])
            cand = []
            d = np.hypot(px - sx, py - sy)
            hit = np.flatnonzero(d < 260.0)
            if len(hit):
                cand.append(hit[0] * step)
                # Ruta por fuera de un asiento exterior sin ver (semilla 34: el plan
                # llega tarde, ya no cabe por dentro; si sale verde no hay espacio para cruzar).
                j = hit[np.argmin(d[hit])]
                ring = max(abs(sx), abs(sy))
                if ring > 1000.0 and max(abs(px[j]), abs(py[j])) > ring:
                    wall = hit[0] * step if wall is None else min(wall, hit[0] * step)
            fwd = (sx - cx) * fx + (sy - cy) * fy
            if fwd > -100.0:
                cand.append(math.hypot(sx - cx, sy - cy))
            if not cand:
                continue
            s = min(cand)
            if vis_only and s > d_feas and not _cam_sees(cx, cy, fx, fy, sx, sy, tan_h, rng):
                continue
            best = s if best is None else min(best, s)
            if (sec, seat) in self.visible:
                best_vis = s if best_vis is None else min(best_vis, s)
        wall_pwm = getattr(C, "ROUTE_UNSEEN_WALL_PWM", None)

        def wcap(v):
            if wall_pwm is None or wall is None or wall > float(getattr(C, "ROUTE_SLOWDOWN_MM", 1300.0)):
                return v
            return int(wall_pwm) if v is None else min(v, int(wall_pwm))

        cap = int(getattr(C, "ROUTE_LAP1_PWM", 120))
        # Nada sin ver cerca adelante: lo ya visto no frena (manda el perfil).
        open_cap = None if getattr(C, "ROUTE_LAP1_OPEN", False) else cap
        if best is None:
            return wcap(open_cap)
        stop = float(getattr(C, "ROUTE_STOP_MM", 750.0))
        slow_mm = float(getattr(C, "ROUTE_SLOWDOWN_MM", 1300.0))
        # Recta de salida del cajón (tc=0): piso propio cerca de asientos sin ver
        # (orillas69-72: ~1 s a rv 130 = ~320 mm/s justo al salir). None = ROUTE_UNSEEN_PWM.
        unseen_pwm = _pwm("ROUTE_UNSEEN_PWM")
        _exit = getattr(C, "ROUTE_EXIT_UNSEEN_PWM", None)
        if _exit is not None and float(getattr(self, "_tc_max", 0) or 0) < 1:
            unseen_pwm = int(_exit)
        # Detenerse solo sirve si la cámara lo está viendo (en ~0.4 s queda
        # resuelto). Fuera de vista se sigue lento: la ruta ya lo esquiva
        # como obstáculo y al avanzar/girar entra a la vista.
        if best_vis is not None and best_vis <= stop:
            # Nunca detenido indefinidamente: la ruta ya esquiva lo desconocido.
            self.stopped += 1
            if self.stopped <= int(getattr(C, "ROUTE_STOP_MAX_FRAMES", 80)):
                return 0
            return wcap(min(cap, unseen_pwm))
        self.stopped = 0
        if best <= slow_mm:
            unseen = min(cap, unseen_pwm)
            ramp = getattr(C, "ROUTE_UNSEEN_RAMP_MM", None)
            if ramp is None or best <= float(ramp):
                return wcap(unseen)
            # v tal que, con latencia y frenando a A_BRAKE, llega a v_unseen a `ramp` mm del asiento.
            K = float(C.ROUTE_PROFILE_K_MM_S_PER_PWM)
            pwm0 = float(C.ROUTE_PROFILE_PWM0)
            a = float(C.ROUTE_PROFILE_A_BRAKE_MM_S2)
            lat = float(C.ROUTE_PROFILE_LATENCY_S)
            vu = K * (unseen - pwm0)
            v = -a * lat + math.sqrt((a * lat) ** 2 + vu * vu + 2.0 * a * (best - float(ramp)))
            top = cap if open_cap is not None else int(C.ROUTE_PROFILE_MAX_PWM)
            return wcap(int(round(min(max(v / K + pwm0, unseen), top))))
        return wcap(open_cap)

    def _tf_ramp(self, tx, ty, th):
        """Correcciones de pose al ESP en rampa, no de golpe.
        orillas750-757: en TODAS las corridas, en la recta N de la vuelta 3 (tc 10-11) el primer ToF bueno a la pared
        exterior corrige la pose 60-124 mm de un jalón (odometría acumula ~100 mm de derrape hacia afuera). El ESP veía
        el carro brincar 100 mm, el PP volteaba 40° (757: +42° a la derecha a 1 m/s; 754: hasta la pared y el rojo
        N/T2). Aquí la posición que ve el ESP se acerca a la del localizador a ROUTE_TF_RAMP_MM_S y el rumbo a
        ROUTE_TF_RAMP_DEG_S."""
        rate = getattr(C, "ROUTE_TF_RAMP_MM_S", None)
        odom = self.loc.odom if self.loc is not None else None
        now = time.monotonic()
        prev = getattr(self, "_tf_prev", None)
        if (rate is None or odom is None or not self.fixed or prev is None or now - prev[3] > 0.5
                or getattr(self, "_far_est", None) not in ("S",)):
            self._tf_prev = (tx, ty, th, now)
            return tx, ty, th
        px, py, _yaw = odom
        def place(t_x, t_y, t_h):
            r = math.radians(t_h)
            fx, fy, lx, ly = math.sin(r), math.cos(r), -math.cos(r), math.sin(r)
            return t_x + px * fx + py * lx, t_y + px * fy + py * ly
        xt, yt = place(tx, ty, th)                      # donde el localizador dice que está
        xp, yp = place(prev[0], prev[1], prev[2])       # donde lo ve el ESP con la transformación anterior
        dt = now - prev[3]
        d = math.hypot(xt - xp, yt - yp)
        if d > float(getattr(C, "ROUTE_TF_RAMP_MAX_MM", 400.0)):
            self._tf_prev = (tx, ty, th, now)           # re-ancla grande: de una
            return tx, ty, th
        step = float(rate) * dt
        if d > step:
            k = step / d
            xt, yt = xp + (xt - xp) * k, yp + (yt - yp) * k
        dh = (th - prev[2] + 180.0) % 360.0 - 180.0
        hstep = float(getattr(C, "ROUTE_TF_RAMP_DEG_S", 10.0)) * dt
        th_n = prev[2] + max(-hstep, min(hstep, dh))
        r = math.radians(th_n)
        fx, fy, lx, ly = math.sin(r), math.cos(r), -math.cos(r), math.sin(r)
        tx_n, ty_n = xt - (px * fx + py * lx), yt - (px * fy + py * ly)
        self._tf_prev = (tx_n, ty_n, th_n, now)
        return tx_n, ty_n, th_n

    def _gap2_points(self, dm, pose, ack) -> list:
        """ROUTE_L1_GAP2 (como los rivales): la señal más cercana que la cámara ve ahora (pie crudo, sin mapa ni asiento)
        y la pared/isla del lado de paso por el ToF de ese lado (geometría si no la ve), todo desde la pose actual: el
        error de pose se cancela. Objetivo = punto medio cara-pared a la altura de la señal; puntos pq (marco del ESP)
        de una rampa cosenoidal desde el carro hasta ahí. [] sin señal a la vista."""
        x, y, hd = pose
        best = None
        for wx, wy, color, fwd, _lat in feet_world(self._g2_feet or (), (x, y), hd):
            if 250.0 <= fwd <= float(getattr(C, "ROUTE_L1_GAP2_RANGE_MM", 1000.0)) and (best is None or fwd < best[3]):
                best = (wx, wy, color, fwd)
        if best is None:
            return []
        wx, wy, color, _f = best
        for nm in "NESW":
            sec = RR._sec(nm, dm.direction)
            u_s, d_s = sec.frame(wx, wy)
            if 700.0 <= u_s <= 2300.0 and -100.0 <= d_s <= 1100.0:
                break
        else:
            return []
        u_c, d_c = sec.frame(x, y)
        h = math.radians(hd)
        psi = math.atan2(math.sin(h) * sec.f[1] - math.cos(h) * sec.f[0], math.sin(h) * sec.f[0] + math.cos(h) * sec.f[1])
        if u_s - u_c < 150.0 or abs(psi) > math.radians(35.0):
            return []
        cw = dm.direction == "CW"
        go_in = (color == "Red") == cw
        face = d_s - SIGN_MM / 2.0 if go_in else d_s + SIGN_MM / 2.0
        right = go_in == cw   # la isla queda a la derecha en CW
        t = _ack_num(ack, "tR" if right else "tL")
        mx = abs(C.SENSOR_MOUNTS["tof_right" if right else "tof_left"][0])
        if t is not None and 30.0 < t < 900.0 and abs(psi) < math.radians(25.0):
            wall = d_c + (-1.0 if go_in else 1.0) * (mx + t) * math.cos(psi)
        else:
            wall = 0.0 if go_in else 1000.0 - (200.0 if sec.name == dm.parking else 0.0)
        m = C.ROBOT_WIDTH_MM / 2.0 + 40.0
        d_t = 0.5 * (face + wall)
        d_t = min(d_t, face - m) if go_in else max(d_t, face + m)
        d_t = min(max(d_t, 100.0), 900.0)
        u_t = u_s - 150.0   # el eje trasero llega al objetivo con la trompa en la señal
        ds = self.shift - self.esp_shift
        ax, ay = self.axis
        out = []
        for a in range(100, 801, 100):
            u = u_c + a
            k = min(max((u - u_c) / max(u_t - u_c, 1.0), 0.0), 1.0)
            d = d_c + (d_t - d_c) * 0.5 * (1.0 - math.cos(math.pi * k))
            px, py = sec.c0 + sec.f * u + sec.n_in * (RR._REF_D - d)
            out.append((float(px) - ds * ax, float(py) - ds * ay))
        return out

    def _pi_points(self) -> list:
        """ps=1: puntos de la ruta nueva adelante del punto más cercano de la Pi (ROUTE_UPLOAD_PI_POINTS_MM),
        en el marco de la ruta activa del ESP. El ESP sigue con ellos su propio pure pursuit (ver config)."""
        if getattr(self, "_g2_pq", None):
            return self._g2_pq
        offs = getattr(C, "ROUTE_UPLOAD_PI_POINTS_MM", ()) or ()
        f = self.follower
        if not offs or f is None or f.i < 0:
            return []
        r = f.route
        n = len(r.x)
        step = r.length_mm / n
        ds = self.esp_shift - self.route_shift   # ruta (marco route_shift) -> marco de la ruta activa del ESP
        ax, ay = self.axis
        out = []
        for o in offs:
            j = (f.i + int(round(float(o) / step))) % n
            out.append((float(r.x[j]) + ds * ax, float(r.y[j]) + ds * ay))
        return out

    def _suffix(self) -> str:
        tf = self.loc.transform() if self.loc is not None else None
        if tf is None:
            return ""
        tx, ty, th = self._tf_ramp(*tf)
        # La ruta activa del ESP puede estar en el marco anterior al arranque
        # ciego resuelto: se le da la transformación de ESE marco.
        ds = self.shift - self.esp_shift
        tx -= ds * self.axis[0]
        ty -= ds * self.axis[1]
        s = f",rt=1,rtx={tx:.1f},rty={ty:.1f},rth={th:.3f}"
        if self.pi_steer:
            s += f",ps=1,pw={self.pi_wheel:.2f}"
            pq = self._pi_points()
            if pq:
                s += ",pq=" + ";".join(f"{x:.0f};{y:.0f}" for x, y in pq)
        if self.late_dodge:
            s += ",ld=1"
        if self.fixed and getattr(self, "pka", None) is not None:
            s += f",pka={self.pka:.0f}"
            if C.ROUTE_PARK_OBS_PRIOR and self._park_observed is not None:
                s += f",pko={self._park_observed.far_along:.0f},pktof=1"
            if (C.ROUTE_PARK_OBS_PRIOR and self._park_observed is None
                    and getattr(self, "_tc_max", 0) >= 11
                    and self._park_vision.estimate is not None):
                s += f",pko={self._park_vision.estimate:.0f}"
            if C.ROUTE_PARK_VISION_REF and self._park_vision.estimate is not None:
                s += f",pkr={self._park_vision.estimate:.0f}"
            if self._park_landmark_delta is not None:
                s += f",pkl={self._park_landmark_delta:.0f}"
            if getattr(self, "pge", 0):
                s += ",pge=1"
            pgn = getattr(self, "pgn", None)
            if pgn is not None:
                s += f",pgn={pgn:.0f}"
            pgf = getattr(self, "pgf", None)
            if pgf is not None:
                s += f",pgf={pgf:.0f}"
        if self.rv is not None:
            s += f",rv={_rv_mando(self.rv)}"
        return s

    @staticmethod
    def _upload_lines(route, paso_mm: float = 40.0, per_line: int = 10) -> list[str]:
        """RTB / RTP / RTE de la ruta (mm del tapete, enteros) para el ESP."""
        k = max(1, int(round(paso_mm / (route.length_mm / len(route.x)))))
        xs = route.x[::k]
        ys = route.y[::k]
        n = len(xs)
        paso = route.length_mm / n
        lines = [f"RTB,{n},{paso:.2f}"]
        for i in range(0, n, per_line):
            pts = ",".join(f"{int(round(xs[j]))},{int(round(ys[j]))}" for j in range(i, min(n, i + per_line)))
            lines.append(f"RTP,{i},{pts}")
        lines.append(f"RTE,{n}")
        return lines

