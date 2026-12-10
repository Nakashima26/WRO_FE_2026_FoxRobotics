"""Ruta de la vuelta en mm del tapete + seguidor pure pursuit por odometría.

Idea: con el mapa de señales conocido, la vuelta entera es una curva fija en
coordenadas del tapete; el carro la sigue con su pose (encoder + IMU), no con
la imagen. La visión solo hace falta para armar el mapa.

Geometría (WRO 2026, reto de obstáculos): pasillo de 1000 mm alrededor de una
isla de 1000×1000. Cada punto de la ruta se describe por una estación de la
vuelta y `d` = distancia a la isla:

* recta (along 1000..2000, lo que mide la isla): punto = cara de la isla + d
  hacia afuera;
* esquina: punto = esquina de la isla + d en la dirección del ángulo (arcos
  concéntricos), así recta y esquina empalman con el mismo d.

Planificador: programación dinámica sobre (estación, d). Estado = (d anterior,
d actual) para poder medir curvatura. Restricciones duras: holgura de la
huella del carro (rectángulo real, eje trasero de referencia) a señales,
paredes, isla y maderas del cajón; radio de giro mínimo; lado de paso de cada
señal (rojo a la derecha, verde a la izquierda). Costo: largo + curvatura² +
castigo por holgura chica. El grafo es acíclico (la estación solo avanza), así
que la DP da el óptimo de la malla.

El punto de referencia del carro es el EJE TRASERO (como el twin y el mapa
digital): con cinemática de bicicleta el eje trasero va tangente a la ruta.
"""

from __future__ import annotations

import ctypes
import math
import os
import time
from dataclasses import dataclass, field

import numpy as np

from .wro_field import (
    INNER_HALF_MM,
    OUTER_HALF_MM,
    PARK_BARRIER_INTO_MM,
    SECTIONS_CW,
    SEATS,
    SIGN_MM,
    _barrier_corners,
    _heading,
    section_to_world,
)
from . import config as C

_LANE_MM = OUTER_HALF_MM - INNER_HALF_MM            # 1000
_REF_D = _LANE_MM / 2.0                              # 500: centro del carril
_CORNER_SIGMA = 0.5 * math.pi * _REF_D               # largo de referencia de la esquina
_SEC_SIGMA = _LANE_MM + _CORNER_SIGMA                # recta (1000) + esquina
_CENTERS = {"N": (0.0, 1000.0), "E": (1000.0, 0.0), "S": (0.0, -1000.0), "W": (-1000.0, 0.0)}

# Carro (eje trasero = 0): adelante 147.6, atrás 21.8, medio ancho 66.
_FRONT_MM = C.ROBOT_LENGTH_MM - C.REAR_OVERHANG_MM
_REAR_MM = C.REAR_OVERHANG_MM
_HALF_W = C.ROBOT_WIDTH_MM / 2.0


@dataclass
class RouteParams:
    n_stations: int = 96            # estaciones por vuelta (~75 mm de referencia)
    d_min: float = 100.0            # rango de d de la malla
    d_max: float = 900.0
    d_step: float = 20.0
    hard_clear_mm: float = 55.0     # holgura mínima de la huella (duro)
    soft_clear_mm: float = 140.0    # debajo de esto se castiga
    r_min_mm: float = 170.0         # radio mínimo (duro), eje trasero
    w_len: float = 1.0              # costo por mm recorrido
    w_kappa: float = 3.0e4          # por mm · κ² (4e5 abría las esquinas: 38/42 limpias vs 42/42)
    w_clear: float = 8.0            # por mm · ((soft - clear)/soft)²
    # Costo por tiempo (False: largo + curvatura, como antes). Con True, el
    # término de largo se multiplica por v_max/v(κ) con el modelo del perfil.
    time_cost: bool = False
    v_min_mm_s: float = 455.0       # piso de velocidad (ROUTE_PROFILE_BASE_PWM)
    v_max_mm_s: float = 805.0       # techo de velocidad en recta (ROUTE_PROFILE_MAX_PWM)
    a_lat_mm_s2: float = 1500.0     # aceleración lateral máxima del perfil
    max_angle_deg: float = 55.0     # tramo contra la dirección del pasillo (duro)
    # Asiento sin ver: pasar pegado a él (por cualquier lado) para que, si al
    # revelarse toca el otro lado, el cambio sea de ~300 mm y no de ~550.
    w_unknown_near: float = 1.5     # por mm · (exceso lateral / 100 mm)
    unknown_near_mm: float = 180.0  # distancia centro-centro sin castigo
    # Premio por estación con un asiento sin ver dentro de la vista de la cámara.
    w_visible: float = 60.0
    view_min_mm: float = 250.0
    view_max_mm: float = 550.0
    view_half_deg: float = 40.0
    step_mm: float = 10.0           # muestreo de la ruta final
    corner_exit_clear_mm: float = 0.0  # reserva blanda ante señales al salir de curva
    corner_exit_inside_extra_mm: float = 0.0  # reserva adicional si se pasa hacia la isla
    sign_extra_mm: float = 0.0      # holgura extra solo blanda (castigo) contra señales; la dura sigue en hard_clear_mm
    l1_island_mm: float = 0.0       # vuelta 1 (hay asientos sin ver): castigo blando en las rectas a d < esto de la isla; 0 = apagado
    suaviza_pp_mm: float = 0.0     # >0: valida la suavizada simulando el seguidor con este lookahead
    suaviza_pp_tol_mm: float = 15.0
    suaviza_pp_zona_mm: float = 600.0
    suaviza_extra: float = 0.0     # con suaviza_fija: donde la DP pasa a menos de suaviza_mm, exigir esto de más
    suaviza_fija: bool = False     # holgura exigida fija desde la ruta de la DP (sin trinquete entre iteraciones)
    suaviza_mm: float = 0.0         # >0: después de la DP, línea de curvatura mínima con esta holgura (o la que ya tenía la DP)
    w_l1_island: float = 20.0       # por estación · ((l1_island_mm - d) / 100 mm)²
    # Esquivable (vuelta 1): con un asiento sin ver entre dodge_from y dodge_to mm adelante (eje trasero, marco de su
    # recta), castigo por estación · (peor desplazamiento lateral a cualquiera de los dos lados de paso − dodge_ok)/100.
    # Así el carro llega al alcance de confirmación desde un carril que todavía alcanza el lado contrario. 0 = apagado.
    w_dodge: float = 0.0
    dodge_ok_mm: float = 260.0
    dodge_from_mm: float = 600.0
    dodge_to_mm: float = 1400.0
    # Vista lejana (vuelta 1): castigo por estado (rumbo incluido) con un asiento sin ver en esa ventana adelante y
    # fuera del campo de la cámara (como los rivales: salir de la esquina mirando la recta). 0 = apagado.
    w_view_far: float = 0.0
    view_far_half_deg: float = 35.0
    view_far_entry: bool = False    # solo antes de la primera fila sin ver de su recta (recta anterior + esquina)
    # Esquina tipo rival (Greenbotics/Carltron): 1 = rectas con asientos sin ver, 2 = todas. En esas rectas los
    # asientos sin ver dejan de ser obstáculo duro (sin compromiso de lado hasta confirmar; el tope sin_ver de
    # route_mode sigue) y la ruta va al centro del pasillo (±center_band_mm) entre center_u0 y center_u1 (along).
    rival_corner: int = 0
    w_center: float = 40.0          # por estación · (exceso fuera de la banda / 100 mm)
    center_band_mm: float = 80.0
    center_u0: float = 600.0        # along de la recta (la 1a fila está en 1000): fin de la esquina
    center_u1: float = 1600.0


def _order(direction: str, start: str = "N") -> list[str]:
    seq = list(SECTIONS_CW) if direction == "CW" else ["N", "W", "S", "E"]
    i = seq.index(start)
    return seq[i:] + seq[:i]


@dataclass
class _Sec:
    name: str
    f: np.ndarray        # adelante (sentido de carrera)
    n_in: np.ndarray     # hacia la isla
    c0: np.ndarray       # centro del carril en along = 0 (pared de atrás)

    def frame(self, x, y):
        """(along, d) de un punto del mundo."""
        p = np.array([x, y], dtype=float) - self.c0
        u = float(p @ self.f)
        lat_in = float(p @ self.n_in)          # hacia la isla, desde el centro del carril
        return u, _REF_D - lat_in


def _sec(name: str, direction: str) -> _Sec:
    h = math.radians(_heading(name, direction))
    f = np.array([math.sin(h), math.cos(h)])
    r = np.array([math.cos(h), -math.sin(h)])            # derecha del sentido
    n_in = r if direction == "CW" else -r                # CW: la isla queda a la derecha
    c = np.array(_CENTERS[name])
    return _Sec(name, f, n_in, c - f * OUTER_HALF_MM)


def _stations(secs: list[_Sec], n: int):
    """Origen O_k y dirección v_k (afuera de la isla) por estación: P = O + d·v."""
    sig = np.arange(n) * (4.0 * _SEC_SIGMA / n)
    O = np.zeros((n, 2))
    V = np.zeros((n, 2))
    sec_idx = np.zeros(n, dtype=int)
    loc_all = np.zeros(n)
    for i, s in enumerate(sig):
        k = int(s // _SEC_SIGMA) % 4
        loc = s - (s // _SEC_SIGMA) * _SEC_SIGMA
        sec = secs[k]
        sec_idx[i] = k
        loc_all[i] = loc
        if loc < _LANE_MM:
            face = sec.c0 + sec.f * (1000.0 + loc) + sec.n_in * _REF_D
            O[i] = face
            V[i] = -sec.n_in
        else:
            th = (loc - _LANE_MM) / _CORNER_SIGMA * (0.5 * math.pi)
            corner = sec.c0 + sec.f * 2000.0 + sec.n_in * _REF_D
            O[i] = corner
            V[i] = -sec.n_in * math.cos(th) + sec.f * math.sin(th)
    return sig, O, V, sec_idx, loc_all


@dataclass
class Route:
    x: np.ndarray
    y: np.ndarray
    heading_deg: np.ndarray      # 0 = +y, 90 = +x (igual que el twin)
    kappa: np.ndarray            # 1/mm, + = a la derecha
    s: np.ndarray                # largo acumulado (mm)
    length_mm: float
    direction: str
    closed: bool = True
    report: dict = field(default_factory=dict)

    def xy(self) -> np.ndarray:
        return np.stack([self.x, self.y], axis=1)


def signs_from_field(field) -> dict:
    return {(s.section, s.seat): s.driving_color for s in field.signs}


def _rect_dist_pose(px, py, x, y, hd_rad, fx=None, fy=None):
    """Distancia de puntos (m,) a huellas (…,) del carro; broadcast: x,y,hd (...), puntos (m).
    fx, fy: sin y cos de hd_rad ya calculados (opcional)."""
    if fx is None:
        fx, fy = np.sin(hd_rad), np.cos(hd_rad)
    dx = px - x[..., None]
    dy = py - y[..., None]
    lon = dx * fx[..., None] + dy * fy[..., None]
    lat = dx * fy[..., None] - dy * fx[..., None]
    lon_c = (_FRONT_MM - _REAR_MM) / 2.0
    hl = (_FRONT_MM + _REAR_MM) / 2.0
    qx = np.abs(lon - lon_c) - hl
    qy = np.abs(lat) - _HALF_W
    return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)


def _corners_pose(x, y, hd_rad, fx=None, fy=None):
    if fx is None:
        fx, fy = np.sin(hd_rad), np.cos(hd_rad)
    rx, ry = fy, -fx
    out = []
    for lon, lat in ((-_REAR_MM, -_HALF_W), (-_REAR_MM, _HALF_W), (_FRONT_MM, _HALF_W), (_FRONT_MM, -_HALF_W)):
        out.append((x + fx * lon + rx * lat, y + fy * lon + ry * lat))
    return out


def _square_pts(cx, cy, half, n=5):
    t = np.linspace(-half, half, n)
    pts = [(cx + a, cy - half) for a in t] + [(cx + a, cy + half) for a in t]
    pts += [(cx - half, cy + a) for a in t[1:-1]] + [(cx + half, cy + a) for a in t[1:-1]]
    return np.array(pts)


_STATIC_CACHE: dict = {}
_GEOM_CACHE: dict = {}
_GRID_CACHE: dict = {}             # gridkey -> malla de estaciones y poses (solo lectura)
_GT_CACHE: dict = {}               # gkey -> (G, MASK) transpuestos para fox_route_dp_sparse_t
_RANGE_CACHE: dict = {}            # gkey -> (ALO, AHI) para fox_route_dp_sparse
_SIGN_CACHE: dict = {}             # (gridkey, cx, cy, sign_extra_mm) -> (celdas planas, dsg) donde la señal baja la holgura
_VIS_CACHE: dict = {}              # (gridkey, ux, uy, ...) -> celdas planas visibles por la cámara
_NATIVE_DP = True                  # False: bucle de la DP en numpy (sin fox_route_dp)


def _station_poses(P):
    """x, y, rumbo de cada (estación, d anterior, d actual): (n, m, m)."""
    prev = np.roll(P, 1, axis=0)
    dx = P[:, None, :, 0] - prev[:, :, None, 0]
    dy = P[:, None, :, 1] - prev[:, :, None, 1]
    hd = np.arctan2(dx, dy)
    xx = np.broadcast_to(P[:, None, :, 0], hd.shape)
    yy = np.broadcast_to(P[:, None, :, 1], hd.shape)
    return xx, yy, hd


def _static_clearance(x, y, hd_rad, obst_pts, fx=None, fy=None):
    """Holgura mínima de la huella en las poses dadas (arrays de igual forma)."""
    if fx is None:
        fx, fy = np.sin(hd_rad), np.cos(hd_rad)
    cs = _corners_pose(x, y, hd_rad, fx, fy)
    wall = OUTER_HALF_MM - np.max([np.maximum(np.abs(cx), np.abs(cy)) for cx, cy in cs], axis=0)
    isl = np.full(x.shape, np.inf)
    for cx, cy in cs:
        ox = np.maximum(np.abs(cx) - INNER_HALF_MM, 0.0)
        oy = np.maximum(np.abs(cy) - INNER_HALF_MM, 0.0)
        inside = (np.abs(cx) < INNER_HALF_MM) & (np.abs(cy) < INNER_HALF_MM)
        d = np.where(inside, -1.0, np.hypot(ox, oy))
        isl = np.minimum(isl, d)
    icorner = np.array([[INNER_HALF_MM * sx, INNER_HALF_MM * sy] for sx in (-1, 1) for sy in (-1, 1)])
    isl = np.minimum(isl, _rect_dist_pose(icorner[:, 0], icorner[:, 1], x, y, hd_rad, fx, fy).min(-1))
    clear = np.minimum(wall, isl)
    if obst_pts is not None and len(obst_pts):
        clear = np.minimum(clear, _rect_dist_pose(obst_pts[:, 0], obst_pts[:, 1], x, y, hd_rad, fx, fy).min(-1))
    return clear


def _dp_geometry(P, prm, side_ok):
    """Por estación k1: G = wl + w_κ·κ² (n,m,m,m), DS = |bc| (n,m,m) y
    MASK = κ fuera de rango o lado no permitido (n,m,m,m). No ve obstáculos."""
    n, m = P.shape[0], P.shape[1]
    kmax = 1.0 / prm.r_min_mm
    kg = _geom_kernel() if _NATIVE_DP else None
    if kg is not None:
        # Mismo cálculo en C (fox_route_geom): mismo orden de operaciones, bit a bit.
        Pc = np.ascontiguousarray(P, dtype=np.float64)
        sok = np.ascontiguousarray(side_ok).view(np.uint8)
        G = np.empty((n, m, m, m))
        DS = np.empty((n, m, m))
        MASK = np.empty((n, m, m, m), dtype=np.uint8)
        kg(n, m, Pc.ctypes.data, sok.ctypes.data, int(prm.time_cost), prm.w_len, prm.w_kappa,
           prm.a_lat_mm_s2, prm.v_min_mm_s, prm.v_max_mm_s, kmax,
           G.ctypes.data, DS.ctypes.data, MASK.ctypes.data)
        return G, DS, MASK.view(bool)
    G = np.empty((n, m, m, m))
    DS = np.empty((n, m, m))
    MASK = np.empty((n, m, m, m), dtype=bool)
    for k1 in range(n):
        k0, k2 = (k1 - 1) % n, (k1 + 1) % n
        A = P[k0][:, None, None, :]
        B = P[k1][None, :, None, :]
        Cc = P[k2][None, None, :, :]
        ab = B - A
        bc = Cc - B
        ac = Cc - A
        cross = ab[..., 0] * bc[..., 1] - ab[..., 1] * bc[..., 0]
        lab = np.hypot(ab[..., 0], ab[..., 1])
        lbc = np.hypot(bc[..., 0], bc[..., 1])
        lac = np.hypot(ac[..., 0], ac[..., 1])
        kap = 2.0 * cross / np.maximum(lab * lbc * lac, 1e-9)       # (m,m,m)
        if prm.time_cost:
            # Costo de tiempo: el tramo cuesta w_len·ds·(v_max/v(κ)), con v(κ) del
            # perfil (sqrt(a_lat/|κ|) acotado). En recta el factor es 1.
            v_k = np.clip(np.sqrt(prm.a_lat_mm_s2 / np.maximum(np.abs(kap), 1e-9)), prm.v_min_mm_s, prm.v_max_mm_s)
            wl = prm.w_len * (prm.v_max_mm_s / v_k)                 # (m,m,m)
        else:
            wl = prm.w_len
        G[k1] = wl + prm.w_kappa * kap * kap
        DS[k1] = lbc[0]
        MASK[k1] = (np.abs(kap) > kmax) | ~side_ok[k1][None, :, :]
    return G, DS, MASK


_KERNELS: dict = {}                # (nombre, FOX_NATIVE) -> función nativa o None


def _native_fn(name, argtypes, restype=None):
    """Kernel nativo por nombre, cacheado por FOX_NATIVE (la carga cuesta ~4 ms por llamada)."""
    try:
        from .native import enabled, get_kernel
        key = (name, enabled())
        if key not in _KERNELS:
            _KERNELS[key] = get_kernel(name, argtypes, restype)
        return _KERNELS[key]
    except Exception:
        return None


def _dp_kernel():
    """fox_route_dp de la biblioteca nativa, o None si no está disponible."""
    i32, vp = ctypes.c_int32, ctypes.c_void_p
    return _native_fn("fox_route_dp", [i32, i32, i32] + [vp] * 10)


def _dp_sparse_kernel():
    """fox_route_dp_sparse de la biblioteca nativa, o None si no está disponible."""
    i32, vp = ctypes.c_int32, ctypes.c_void_p
    return _native_fn("fox_route_dp_sparse", [i32, i32, i32] + [vp] * 12)


def _dp_sparse_t_kernel():
    """fox_route_dp_sparse_t (G y MASK transpuestos), o None."""
    i32, vp = ctypes.c_int32, ctypes.c_void_p
    return _native_fn("fox_route_dp_sparse_t", [i32, i32, i32] + [vp] * 13)


def _geom_kernel():
    """fox_route_geom de la biblioteca nativa, o None si no está disponible."""
    i32, vp, f64 = ctypes.c_int32, ctypes.c_void_p, ctypes.c_double
    return _native_fn("fox_route_geom", [i32, i32, vp, vp, i32] + [f64] * 6 + [vp] * 3)


def plan(*a, **k) -> "Route":
    """Planificador (ver _plan). Los reintentos internos llaman a _plan, no a plan: un plan = una llamada."""
    return _plan(*a, **k)


def _plan(direction: str, seats: dict, parking: str | None = None,
         prm: RouteParams | None = None, start_section: str | None = None,
         laps: int = 3, unknown=None, anchor=None, lock=None,
         park_w: float | None = None, extra=None, hug=None, fallback_anchor=None) -> Route:
    """seats: {(sección, asiento): "Red"|"Green"} en el marco del tapete.

    park_w: w0 del cajón en su recta (None = el del programa oficial).
    extra: obstáculos sueltos [(x, y, "Red"|"Green"|None)] fuera de los
    asientos (arranque ciego: la señal vista antes de saber dónde está el
    carro, o la fila interior de la recta del cajón como cerca). Con color
    llevan regla de lado; sin color, solo holgura.

    hug: (d, a0, a1, peso) final sin vuelta en U: castigo por mm a estar lejos de d (distancia a la isla)
    en las estaciones con along (0 = centro de la recta de salida) entre a0 y a1; lleva el carro a la
    pared del cajón antes del escaneo. Las reglas de lado de las señales siguen duras.

    unknown: asientos todavía sin ver (vuelta 1): obstáculo sin lado de paso,
    la ruta no pasa por donde podría haber una señal.
    anchor: (x, y[, rumbo]) del carro: la ruta pasa por ahí (±30 mm) y, con
    rumbo, sale en esa dirección. Para el primer plan.
    lock: {estación: d} de la ruta anterior delante del carro: la ruta nueva
    empata EXACTO ahí (posición y rumbo) y solo cambia después; mientras sube
    la ruta nueva al ESP el carro sigue por ese tramo de todos modos.
    fallback_anchor: (x, y, rumbo) del carro para cuando el lock no cabe ni acortado: en vez de una ruta libre
    que ignora al carro (orillas748: 570 mm a un lado, del lado ilegal del rojo), una que sale de donde está.

    Devuelve UNA vuelta cerrada (la vuelta del medio de una DP de `laps` vueltas
    desenrolladas, para que el empalme del cierre sea el régimen permanente).
    """
    t0 = time.perf_counter()
    prm = prm or RouteParams()
    order = _order(direction, start_section or "N")
    secs = [_sec(nm, direction) for nm in order]
    n = prm.n_stations
    gridkey = (direction, start_section or "N", n, prm.d_min, prm.d_max, prm.d_step)
    grid = _GRID_CACHE.get(gridkey) if getattr(C, "ROUTE_FAST_PLAN", True) else None
    if grid is None:
        sig, O, V, sec_idx, loc = _stations(secs, n)
        D = np.arange(prm.d_min, prm.d_max + 0.5, prm.d_step)
        P = O[:, None, :] + D[None, :, None] * V[:, None, :]          # (n, m, 2)
        xx, yy, hd = _station_poses(P)
        grid = _GRID_CACHE[gridkey] = (sig, O, V, sec_idx, loc, D, P, xx, yy, hd, np.sin(hd), np.cos(hd))
    sig, O, V, sec_idx, loc, D, P, xx, yy, hd, shd, chd = grid       # la malla solo depende de gridkey; solo lectura
    m = len(D)

    # Obstáculos puntuales: señales y maderas.
    pillars = []
    side_rules = []          # (estación, máscara de d permitidos)
    for (sname, seat), color in seats.items():
        if sname not in order or seat not in SEATS:
            continue
        h, w = SEATS[seat]
        px, py = section_to_world(sname, h, w)
        pillars.append((px, py, color))
        sec = secs[order.index(sname)]
        u, d_p = sec.frame(px, py)
        k = order.index(sname)
        st = int(round((k * _SEC_SIGMA + (u - 1000.0)) / (4.0 * _SEC_SIGMA / n))) % n
        right_is_in = direction == "CW"
        go_in = (color == "Red") == right_is_in            # pasar del lado de la isla
        side_rules.append((st, D < d_p if go_in else D > d_p))
    extra_centers = []
    for ex, ey, color in (extra or ()):
        if color is None:
            extra_centers.append((ex, ey))
            continue
        pillars.append((ex, ey, color))
        best = None
        for k_s, sec in enumerate(secs):
            u, d_p = sec.frame(ex, ey)
            if -100.0 <= u <= 3100.0 and -100.0 <= d_p <= 1100.0 and 700.0 <= u <= 2300.0:   # el marco supuesto del arranque ciego corre la fila hasta ±~700 mm; con 1000..2000 se perdía el lado
                best = (k_s, u, d_p)
                break
        if best is None:
            continue
        k_s, u, d_p = best
        st = int(round((k_s * _SEC_SIGMA + (u - 1000.0)) / (4.0 * _SEC_SIGMA / n))) % n
        go_in = (color == "Red") == (direction == "CW")
        side_rules.append((st, D < d_p if go_in else D > d_p))
    # Holgura por (estación k, d anterior j, d actual i): rumbo = P[k,i] - P[k-1,j].
    # Paredes, isla y maderas no cambian en la carrera: caché por (sentido,
    # cajón, malla). Las señales (conocidas o posibles) se suman encima, solo
    # en las estaciones cercanas, como círculo de la diagonal de la señal
    # (conservador: hasta 10 mm de más contra una cara).
    # La malla (O, P) solo depende de sentido, recta de salida y rango de d: paredes,
    # isla, señales y vista se cachean por malla; las maderas del cajón aparte, porque
    # park_w cambia al fijar el arranque (antes eso recalculaba todo: ~45 ms).
    bar_extra = float(getattr(C, "ROUTE_BARRIER_EXTRA_MM", 0.0) or 0.0)
    if hug is not None:   # final al cajón: el carro real sale de la esquina 8-10 cm más abierto que el plan (orillas402-406)
        bar_extra = max(bar_extra, float(getattr(C, "ROUTE_FINAL_BARRIER_EXTRA_MM", 0.0) or 0.0))
    ckey = gridkey + (parking, park_w, bar_extra)
    clear = _STATIC_CACHE.get(ckey)
    if clear is None:
        base = _STATIC_CACHE.get(gridkey)
        if base is None:
            base = np.empty((n, m, m))
            for k in range(n):
                base[k] = _static_clearance(xx[k], yy[k], hd[k], None, shd[k], chd[k])
            _STATIC_CACHE[gridkey] = base
        clear = base.copy()
        if parking is not None:
            bpts = []
            for box in _barrier_corners(parking, *(() if park_w is None else (park_w,))):
                xs = [p[0] for p in box]
                ys = [p[1] for p in box]
                bpts += [(a, b) for a in np.linspace(min(xs), max(xs), 3)
                         for b in np.linspace(min(ys), max(ys), 9)]
            bar = np.array(bpts)
            fast_bar = getattr(C, "ROUTE_FAST_PLAN", True) and prm.soft_clear_mm <= 300.0
            r_bar = math.hypot(max(_FRONT_MM, _REAR_MM), _HALF_W) + 300.0
            for k in range(n):
                near = bar[np.hypot(bar[:, 0] - O[k, 0], bar[:, 1] - O[k, 1]) < 1300.0]
                if len(near) and fast_bar:
                    # Solo las poses a menos de R de la madera: más lejos la holgura pasa de 300 mm y ni el castigo ni
                    # el descarte la ven (soft_clear <= 300), así que se salta (misma ruta, ~4x menos cálculo).
                    sel = np.flatnonzero(np.hypot(P[k][:, None, 0] - near[None, :, 0], P[k][:, None, 1] - near[None, :, 1]).min(1) < r_bar)
                    if len(sel):
                        clear[k][:, sel] = np.minimum(clear[k][:, sel], _rect_dist_pose(
                            near[:, 0], near[:, 1], xx[k][:, sel], yy[k][:, sel], hd[k][:, sel], shd[k][:, sel], chd[k][:, sel]).min(-1) - bar_extra)
                elif len(near):
                    clear[k] = np.minimum(clear[k], _rect_dist_pose(near[:, 0], near[:, 1], xx[k], yy[k], hd[k], shd[k], chd[k]).min(-1) - bar_extra)
        _STATIC_CACHE[ckey] = clear
    clear = clear.copy()
    centers = [(px, py) for px, py, _c in pillars] + extra_centers
    soft_secs = set()
    if prm.rival_corner and unknown:
        soft_secs = {sname for sname, seat in unknown if sname in order and seat in SEATS and (sname, seat) not in seats}
    for sname, seat in (unknown or ()):
        if sname in order and seat in SEATS and (sname, seat) not in seats and sname not in soft_secs:
            centers.append(section_to_world(sname, *SEATS[seat]))
    exit_signs = {}
    if prm.corner_exit_clear_mm > 0.0:
        for sname, seat in set(seats).union(unknown or ()):
            if sname not in order or seat not in SEATS:
                continue
            xy = section_to_world(sname, *SEATS[seat])
            along, _ = secs[order.index(sname)].frame(*xy)
            if 1000.0 <= along <= 1500.0:
                color = seats.get((sname, seat))
                inside = color is not None and (color == "Red") == (direction == "CW")
                exit_signs[xy] = prm.corner_exit_clear_mm + (prm.corner_exit_inside_extra_mm if inside else 0.0)
    exit_clear = np.full_like(clear, np.inf) if exit_signs else None
    sign_pen = np.full_like(clear, np.inf) if prm.sign_extra_mm > 0.0 else None
    r_sign = SIGN_MM / 2.0 * math.sqrt(2.0)
    for cx, cy in centers:
        sk = (gridkey, float(cx), float(cy), prm.sign_extra_mm)
        if sk not in _SIGN_CACHE:
            ks = np.flatnonzero(np.hypot(O[:, 0] - cx, O[:, 1] - cy) < 1150.0)
            idx = np.empty(0, np.intp)
            dsg = np.empty(0)
            if len(ks) > 0:
                dsg = _rect_dist_pose(np.array([cx]), np.array([cy]), xx[ks], yy[ks], hd[ks], shd[ks], chd[ks])[..., 0] - r_sign
                # clear <= base siempre: solo se guardan las celdas donde la señal puede bajar la holgura
                low = dsg - prm.sign_extra_mm < _STATIC_CACHE[gridkey][ks]
                idx = np.ravel_multi_index((ks[np.nonzero(low)[0]],) + np.nonzero(low)[1:], clear.shape)
                dsg = dsg[low]
            _SIGN_CACHE[sk] = (idx, dsg)
        idx, dsg = _SIGN_CACHE[sk]
        cf = clear.reshape(-1)
        cf[idx] = np.minimum(cf[idx], dsg)
        if sign_pen is not None:
            sp = sign_pen.reshape(-1)
            sp[idx] = np.minimum(sp[idx], dsg - prm.sign_extra_mm)
        if (cx, cy) in exit_signs:
            # El caché descarta celdas donde gana la pared; para la reserva
            # necesitamos la distancia a la señal incluso en esas celdas.
            ks = np.flatnonzero(np.hypot(O[:, 0] - cx, O[:, 1] - cy) < 1150.0)
            distances = _rect_dist_pose(
                np.array([cx]), np.array([cy]), xx[ks], yy[ks], hd[ks], shd[ks], chd[ks]
            )[..., 0] - r_sign
            exit_clear[ks] = np.minimum(exit_clear[ks], distances - exit_signs[cx, cy])
    bad = clear < prm.hard_clear_mm
    if sign_pen is not None:
        np.minimum(clear, sign_pen, out=clear)   # solo el castigo ve la holgura extra de señales
    if exit_clear is not None:
        # Anticipar la separación al elegir el arco. El umbral duro y
        # las restricciones de lado se calculan con la huella original.
        np.minimum(clear, exit_clear, out=clear)
    # w·clip((soft - clear)/soft, 0)² en un solo buffer (mismas operaciones por elemento)
    pen = np.subtract(prm.soft_clear_mm, clear)
    pen /= prm.soft_clear_mm
    np.clip(pen, 0.0, None, out=pen)
    np.square(pen, out=pen)
    pen *= prm.w_clear
    bonus = np.zeros((n, m, m))
    if prm.w_unknown_near > 0.0:
        for sname, seat in (unknown or ()):
            if sname not in order or seat not in SEATS or (sname, seat) in seats or sname in soft_secs:
                continue
            ux, uy = section_to_world(sname, *SEATS[seat])
            nk = (gridkey, "near", float(ux), float(uy), prm.w_unknown_near, prm.unknown_near_mm)
            if nk not in _VIS_CACHE:
                T = np.roll(O, -1, axis=0) - np.roll(O, 1, axis=0)
                T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-9)
                along = np.abs((ux - O[:, 0]) * T[:, 0] + (uy - O[:, 1]) * T[:, 1])
                ks = np.flatnonzero((along < 300.0) & (np.hypot(O[:, 0] - ux, O[:, 1] - uy) < 1150.0))
                runs = []
                if len(ks):
                    dist = np.hypot(P[ks, :, 0] - ux, P[ks, :, 1] - uy)                 # (k, m)
                    near_pen = (prm.w_unknown_near * np.clip(dist - prm.unknown_near_mm, 0.0, None) / 100.0)[:, None, :]
                    # por tramos de estaciones seguidas: suma in situ sobre vistas, sin copiar pen[ks]
                    for r in np.split(np.arange(len(ks)), np.flatnonzero(np.diff(ks) != 1) + 1):
                        runs.append((slice(int(ks[r[0]]), int(ks[r[-1]]) + 1), near_pen[r[0]:r[-1] + 1]))
                _VIS_CACHE[nk] = runs
            runs = _VIS_CACHE[nk]
            if not runs:
                continue
            for sl, npn in runs:
                pen[sl] += npn
            if prm.w_visible > 0.0:
                # Premio por estación desde la que la cámara lo vería (zona de
                # detección medida ~98 %): la ruta pasa mirándolo y se resuelve.
                cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
                vk = (gridkey, float(ux), float(uy), cam, prm.view_min_mm, prm.view_max_mm, prm.view_half_deg)
                if vk not in _VIS_CACHE:
                    kv = np.flatnonzero(np.hypot(O[:, 0] - ux, O[:, 1] - uy) < 1500.0)
                    s, c = shd[kv], chd[kv]
                    cx = xx[kv] + cam * s
                    cy = yy[kv] + cam * c
                    dxs, dys = ux - cx, uy - cy
                    fwd = dxs * s + dys * c
                    latv = dxs * c - dys * s
                    dist = np.hypot(fwd, latv)
                    vis = (fwd > 0) & (dist >= prm.view_min_mm) & (dist <= prm.view_max_mm) & (
                        np.abs(latv) <= fwd * math.tan(math.radians(prm.view_half_deg)))
                    nz = np.nonzero(vis)
                    _VIS_CACHE[vk] = np.ravel_multi_index((kv[nz[0]],) + nz[1:], bonus.shape)
                bonus.reshape(-1)[_VIS_CACHE[vk]] -= prm.w_visible   # ~1 % de celdas visibles: solo esas
    if (prm.w_dodge > 0.0 or prm.w_view_far > 0.0) and unknown:
        _dodge_view_pen(pen, unknown, seats, order, secs, gridkey, P, xx, yy, hd, prm, direction)
    if hug is not None:
        d_h, a0, a1, w_h = hug
        dsig = 4.0 * _SEC_SIGMA / n
        parking_idx = order.index(parking) if parking in order else 0
        k_par = parking_idx * (n // 4)   # estación donde empieza la recta del cajón
        row = w_h * ((D[None, :] - d_h) / 100.0) ** 2
        straight_only = C.ROUTE_FINAL_HUG_STRAIGHT_ONLY
        for k in range(n):
            # Un a0 largo puede alcanzar la esquina y la recta anteriores.
            if straight_only and (sec_idx[k] != parking_idx or loc[k] >= _LANE_MM):
                continue
            a = -0.5 * _LANE_MM + (((k - k_par + n // 2) % n) - n // 2) * dsig
            if a0 <= a <= a1:
                pen[k] += row
    if prm.rival_corner and unknown:
        for sname in (order if prm.rival_corner >= 2 else sorted(soft_secs)):
            ck = (gridkey, "center", sname, prm.w_center, prm.center_band_mm, prm.center_u0, prm.center_u1)
            if ck not in _VIS_CACHE:
                sec = secs[order.index(sname)]
                rel = P - sec.c0
                u = rel @ sec.f
                d = _REF_D - rel @ sec.n_in
                win = (u >= prm.center_u0) & (u <= prm.center_u1) & (d >= -300.0) & (d <= 1100.0)
                _VIS_CACHE[ck] = prm.w_center * np.clip(np.abs(d - _REF_D) - prm.center_band_mm, 0.0, None) / 100.0 * win
            pen += _VIS_CACHE[ck][:, None, :]
    if prm.l1_island_mm > 0.0 and unknown:
        # Vuelta 1: pegado a la isla la cámara ve tarde las dos filas (936-944 CCW: mediana 180-245 mm de la isla).
        pen[loc < _LANE_MM] += prm.w_l1_island * np.clip((prm.l1_island_mm - D) / 100.0, 0.0, None) ** 2
    return _solve(direction, seats, parking, prm, start_section, laps, unknown, anchor, lock, park_w, extra, hug,
                  t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars, fallback_anchor=fallback_anchor)


def _dodge_view_pen(pen, unknown, seats, order, secs, gridkey, P, xx, yy, hd, prm, direction):
    """w_dodge / w_view_far (ver RouteParams), sumados a pen in situ. Solo depende de la malla y del asiento: caché.

    Ventana = distancia en línea recta (cámara o eje) al asiento entre dodge_from y dodge_to: así cuenta también la
    recta anterior y la esquina (reales CW 1114-1118: S/T2 interior de la primera fila nunca entró a la cámara porque
    la esquina E->S se tomó por fuera; quedó sin ver toda la vuelta 1 y sin_ver costó 6-8.6 s)."""
    marg = SIGN_MM / 2.0 * math.sqrt(2.0) + _HALF_W + prm.hard_clear_mm
    cam = float(getattr(C, "CAMERA_FWD_MM", 140.0))
    live = [(sname, seat) for sname, seat in unknown if sname in order and seat in SEATS and (sname, seat) not in seats]
    first = {}                                                             # recta -> along de su primera fila sin ver
    for sname, seat in live:
        u = secs[order.index(sname)].frame(*section_to_world(sname, *SEATS[seat]))[0]
        first[sname] = min(first.get(sname, u), u)
    tan_v = math.tan(math.radians(prm.view_far_half_deg))
    for sname, seat in live:
        ux, uy = section_to_world(sname, *SEATS[seat])
        u_end = first[sname] - 150.0   # esquivable: solo antes de la primera fila sin ver de su recta
        key = (gridkey, "dodge", float(ux), float(uy), u_end, direction, prm.w_dodge, prm.dodge_ok_mm, prm.dodge_from_mm,
               prm.dodge_to_mm, prm.w_view_far, prm.view_far_half_deg, prm.view_far_entry, marg, cam)
        if key not in _VIS_CACHE:
            sec = secs[order.index(sname)]
            u_s, d_s = sec.frame(ux, uy)
            dist = np.hypot(P[..., 0] - ux, P[..., 1] - uy)                 # (n, m)
            near = (dist >= prm.dodge_from_mm - cam) & (dist <= prm.dodge_to_mm)
            ks = np.flatnonzero(near.any(axis=1))
            row = None
            if prm.w_dodge > 0.0 and len(ks):
                rel = P[ks] - sec.c0
                u = rel @ sec.f
                d = _REF_D - rel @ sec.n_in
                win = near[ks] & (u <= u_end) & (u >= u_end - prm.dodge_to_mm)
                row = prm.w_dodge * np.clip(np.abs(d - d_s) + marg - prm.dodge_ok_mm, 0.0, None) / 100.0 * win
            cells = np.empty(0, np.intp)
            if prm.w_view_far > 0.0 and len(ks):
                s, c = np.sin(hd[ks]), np.cos(hd[ks])                       # (k, m, m): rumbo del tramo j->i
                dx = ux - (xx[ks] + cam * s)
                dy = uy - (yy[ks] + cam * c)
                fwd = dx * s + dy * c
                lat = dx * c - dy * s
                r = np.hypot(dx, dy)
                out = ((r >= prm.dodge_from_mm) & (r <= prm.dodge_to_mm)
                       & ((fwd <= 0.0) | (np.abs(lat) > fwd * tan_v)))
                out &= (((P[ks] - sec.c0) @ sec.f) < (u_end if prm.view_far_entry else u_s))[:, None, :]   # antes de pasarlo
                nz = np.nonzero(out)
                cells = np.ravel_multi_index((ks[nz[0]],) + nz[1:], pen.shape)
            _VIS_CACHE[key] = (ks, row, cells)
        ks, row, cells = _VIS_CACHE[key]
        if row is not None:
            pen[ks] += row[:, None, :]
        if len(cells):
            pen.reshape(-1)[cells] += prm.w_view_far


def _shorter(lock: dict, n: int) -> dict:
    """La mitad de adelante del lock (estaciones en orden de avance)."""
    keys = sorted(lock, key=lambda k: (int(k) - min(lock)) % n)
    return {k: lock[k] for k in keys[: len(keys) // 2]}


def _solve(direction, seats, parking, prm, start_section, laps, unknown, anchor, lock, park_w, extra, hug,
           t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars, fallback_anchor=None) -> Route:
    """Reglas de lado, ancla, lock y la DP sobre lo ya preparado por _plan (holguras, castigos): los reintentos
    por lock/ancla infactibles repiten solo esto, no el cálculo de holguras."""
    allowed_d = np.ones((n, m), dtype=bool)
    for st, mask in side_rules:
        allowed_d[st] &= mask
    if lock and getattr(C, "ROUTE_FAST_PLAN", True):
        # Un lock sin d permitido o sin d libre de choque en alguna estación es infactible seguro (condición necesaria
        # de la DP): se salta directo al lock más corto, el que la cadena de reintentos alcanzaría tras una DP por intento.
        def dead(lk):
            for k, dv in lk.items():
                row = allowed_d[int(k) % n] & (np.abs(D - dv) <= 0.5 * prm.d_step)
                if not (row.any() and (~bad[int(k) % n][:, row]).any()):
                    return True
            return False
        had_lock = bool(lock)
        while lock and dead(lock):
            lock = _shorter(lock, n) or None
        if had_lock and not lock and anchor is None and fallback_anchor is not None:
            anchor, fallback_anchor = fallback_anchor, None
    if anchor is not None:
        dist = np.hypot(P[..., 0] - anchor[0], P[..., 1] - anchor[1])     # (n, m)
        ka, ja = np.unravel_index(int(np.argmin(dist)), dist.shape)
        near_d = np.abs(D - D[ja]) <= 30.0
        allowed_d[ka] &= near_d
        # sin dejar estaciones vacías (si choca con una regla de lado, manda el ancla)
        if not allowed_d[ka].any():
            allowed_d[ka] = near_d
        if len(anchor) > 2:
            h = math.radians(anchor[2])
            f = np.array([math.sin(h), math.cos(h)])
            for step, tol in ((1, 12.0), (2, 20.0)):
                kb = (ka + step) % n
                seg = P[kb] - P[ka, ja]
                cosang = (seg @ f) / np.maximum(np.linalg.norm(seg, axis=1), 1e-9)
                ok = cosang >= math.cos(math.radians(tol))
                if (allowed_d[kb] & ok).any():
                    allowed_d[kb] &= ok
    if anchor is not None and getattr(C, "ROUTE_FAST_PLAN", True) and not (~bad[ka][:, allowed_d[ka]]).any():
        # El ancla cae donde todo choca: infactible con cualquier lock; la cadena de reintentos terminaba sin ancla ni lock.
        return _solve(direction, seats, parking, prm, start_section, laps, unknown, None, None, park_w, extra, hug,
                      t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars)
    for k, dval in (lock or {}).items():
        allowed_d[int(k) % n] &= np.abs(D - dval) <= 0.5 * prm.d_step

    INF = 1e18
    N = laps * n
    # Geometría de la DP (no depende de obstáculos): caché por sentido, cajón de
    # salida, malla y parámetros de costo/curvatura.
    gkey = (direction, start_section or "N", n, prm.d_min, prm.d_max, prm.d_step, prm.w_len, prm.w_kappa,
            prm.time_cost, prm.a_lat_mm_s2, prm.v_min_mm_s, prm.v_max_mm_s, prm.r_min_mm, prm.max_angle_deg)
    geo = _GEOM_CACHE.get(gkey)
    if geo is None:
        # Ángulo de cada tramo (b en k -> c en k+1) contra la dirección del pasillo:
        # sin esto la DP "brinca" de lado entre estaciones (la curvatura de 3 puntos
        # no lo ve y la holgura solo se mide en las estaciones).
        lane_t = P[(np.arange(n) + 1) % n] - P                     # (n, m, 2) mismo d
        lane_t /= np.linalg.norm(lane_t, axis=-1, keepdims=True)
        max_cos = math.cos(math.radians(prm.max_angle_deg))
        side_ok = np.empty((n, m, m), dtype=bool)
        for k in range(n):
            seg = P[(k + 1) % n][None, :, :] - P[k][:, None, :]      # (b, c, 2)
            ln = np.linalg.norm(seg, axis=-1)
            cosang = (seg[..., 0] * lane_t[k][:, None, 0] + seg[..., 1] * lane_t[k][:, None, 1]) / np.maximum(ln, 1e-9)
            side_ok[k] = cosang >= max_cos
        geo = _GEOM_CACHE[gkey] = _dp_geometry(P, prm, side_ok)
    G, DS, MASK = geo
    # V[a, b]: costo de llegar con d_{t-1}=a, d_t=b. Arranque libre en t=1.
    Vc = np.where(bad[1] | ~allowed_d[1][None, :], INF, 0.0)
    back = np.zeros((N, m, m), dtype=np.int16)
    kern = _dp_kernel() if _NATIVE_DP else None
    if kern is not None:
        # Mismo bucle en C (fox_route_dp): mismas operaciones y orden, bit a bit.
        penc = np.ascontiguousarray(pen, dtype=np.float64)
        bonc = np.ascontiguousarray(bonus, dtype=np.float64)
        badu = np.ascontiguousarray(bad).view(np.uint8)
        alu = np.ascontiguousarray(allowed_d).view(np.uint8)
        Vc = np.ascontiguousarray(Vc, dtype=np.float64)
        Vtmp = np.empty((m, m))
        sparse = _dp_sparse_kernel() if os.environ.get("FOX_DP_SPARSE", "1") != "0" else None
        if sparse is not None:
            # Solo recorre a permitidos por (k,b,c): mismo resultado que el bucle denso.
            if gkey not in _RANGE_CACHE:
                ok = ~MASK                                   # (n, a, b, c)
                anyv = ok.any(axis=1)
                alo = np.where(anyv, ok.argmax(axis=1), m).astype(np.int16)
                ahi = np.where(anyv, m - 1 - ok[:, ::-1].argmax(axis=1), -1).astype(np.int16)
                _RANGE_CACHE[gkey] = (np.ascontiguousarray(alo), np.ascontiguousarray(ahi))
            alo, ahi = _RANGE_CACHE[gkey]
            sp_t = _dp_sparse_t_kernel() if getattr(C, "ROUTE_FAST_PLAN", True) else None
            if sp_t is not None:
                # Mismo cálculo con G y MASK transpuestos a [k][b][c][a] (lectura contigua; mismo resultado bit a bit).
                if gkey not in _GT_CACHE:
                    _GT_CACHE[gkey] = (np.ascontiguousarray(G.transpose(0, 2, 3, 1)),
                                       np.ascontiguousarray(MASK.transpose(0, 2, 3, 1)).view(np.uint8))
                GT, MT = _GT_CACHE[gkey]
                Vt = np.empty((m, m))
                sp_t(n, m, N, GT.ctypes.data, DS.ctypes.data, MT.ctypes.data,
                     penc.ctypes.data, bonc.ctypes.data, badu.ctypes.data, alu.ctypes.data,
                     alo.ctypes.data, ahi.ctypes.data,
                     Vc.ctypes.data, Vtmp.ctypes.data, back.ctypes.data, Vt.ctypes.data)
            else:
                sparse(n, m, N, G.ctypes.data, DS.ctypes.data, MASK.view(np.uint8).ctypes.data,
                       penc.ctypes.data, bonc.ctypes.data, badu.ctypes.data, alu.ctypes.data,
                       alo.ctypes.data, ahi.ctypes.data,
                       Vc.ctypes.data, Vtmp.ctypes.data, back.ctypes.data)
        else:
            kern(n, m, N, G.ctypes.data, DS.ctypes.data, MASK.view(np.uint8).ctypes.data,
                 penc.ctypes.data, bonc.ctypes.data, badu.ctypes.data, alu.ctypes.data,
                 Vc.ctypes.data, Vtmp.ctypes.data, back.ctypes.data)
    else:
        for t in range(1, N - 1):
            k1, k2 = t % n, (t + 1) % n
            step = DS[k1][None, :, :] * (G[k1] + pen[k2][None, :, :]) + bonus[k2][None, :, :]
            step = np.where(MASK[k1] | bad[k2][None, :, :] | ~allowed_d[k2][None, None, :], INF, step)
            tot = Vc[:, :, None] + step                                 # (a,b,c)
            arg = np.argmin(tot, axis=0)                                # (b,c)
            back[t + 1] = arg
            Vc = np.take_along_axis(tot, arg[None], axis=0)[0]
            Vc = np.minimum(Vc, INF)
    # Reconstrucción
    b, c = np.unravel_index(int(np.argmin(Vc)), Vc.shape)
    feasible = Vc[b, c] < INF / 2
    # Los reintentos van antes de armar la ruta: la de un intento infactible se descartaba.
    if not feasible and lock:
        # El tramo fijo ya no cabe con lo nuevo: se acorta (la mitad) y se reintenta.
        shorter = _shorter(lock, n) or None
        if shorter is None and anchor is None and fallback_anchor is not None:
            return _solve(direction, seats, parking, prm, start_section, laps, unknown, fallback_anchor, None, park_w,
                          extra, hug, t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars)
        return _solve(direction, seats, parking, prm, start_section, laps, unknown, anchor, shorter, park_w, extra, hug,
                      t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars, fallback_anchor=fallback_anchor)
    if not feasible and anchor is not None:
        # El ancla cae donde no cabe (p. ej. el carro pegado a algo): sin ancla.
        return _solve(direction, seats, parking, prm, start_section, laps, unknown, None, None, park_w, extra, hug,
                      t0, n, m, D, P, O, V, pen, bonus, bad, side_rules, pillars)
    if not feasible and unknown:
        # Lo desconocido tapa el paso: se planea solo con lo conocido.
        return _plan(direction, seats, parking, prm, start_section, laps, None, None,
                    park_w=park_w, extra=extra, hug=hug)
    path = [int(c), int(b)]
    bf, mm = back.reshape(-1), m * m
    for t in range(N - 1, 1, -1):
        path.append(bf.item(t * mm + path[-1] * m + path[-2]))     # back[t][path[-1], path[-2]]
    path = path[::-1]                                # d index por t = 0..N-1
    di = np.array(path[:N])
    mid = di[n:2 * n] if laps >= 3 else di[-n:]
    d_lap = D[mid].astype(float)
    xy = O + d_lap[:, None] * V
    route = _resample(xy, prm.step_mm, direction)
    if prm.suaviza_mm > 0.0 and feasible and hug is None and not extra:
        s = _suaviza(xy, direction, parking, park_w, pillars, unknown, prm, lock, anchor, O, V, D, side_rules)
        if s is not None:
            route, d_lap = s
    route.report = check(route, pillars, parking, park_w)
    route.report["feasible"] = bool(feasible)
    route.report["continuidad"] = "lock" if lock else ("ancla" if anchor is not None else "libre")
    route.report["junction_dd"] = float(abs(D[di[2 * n]] - D[di[n]])) if laps >= 3 else 0.0
    route.report["solve_ms"] = (time.perf_counter() - t0) * 1000.0
    route.d_stations = d_lap
    route.pillars = pillars
    route.station_O = O
    route.station_V = V
    route.feasible = bool(feasible)
    return route


def _pp_min_dist(Q, look_mm, pts, ds=25.0, k_max=1.0 / 180.0):
    """Distancia mínima de cada punto `pts` a la trayectoria de un pure pursuit (lookahead `look_mm`) sobre el lazo Q."""
    c = np.vstack([Q, Q[:1]])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(c, axis=0).T))])
    n = max(int(s[-1] / 10.0), 8)
    q = np.arange(n) * s[-1] / n
    R = np.stack((np.interp(q, s, c[:, 0]), np.interp(q, s, c[:, 1])), axis=1)   # lazo cada ~10 mm
    step = s[-1] / n
    la = int(round(look_mm / step))
    p = R[0].astype(float).copy()
    th = math.atan2(R[1, 1] - R[0, 1], R[1, 0] - R[0, 0])
    u = 0
    traj = []
    w = np.arange(-5, int(3 * ds / step) + 6)
    for _ in range(int((s[-1] + 1000.0) / ds)):
        cand = (u + w) % n
        u = int(cand[int(np.argmin(np.hypot(R[cand, 0] - p[0], R[cand, 1] - p[1])))])
        g = R[(u + la) % n] - p
        lat = -math.sin(th) * g[0] + math.cos(th) * g[1]
        k = max(-k_max, min(k_max, 2.0 * lat / max(float(g @ g), 1.0)))
        th += k * ds
        p = p + ds * np.array((math.cos(th), math.sin(th)))
        traj.append(p)
    T = np.asarray(traj)
    return np.hypot(pts[:, None, 0] - T[None, :, 0], pts[:, None, 1] - T[None, :, 1]).min(1)


def _suaviza(xy, direction, parking, park_w, pillars, unknown, prm, lock, anchor, O, V, D, side_rules):
    """Línea de curvatura mínima alrededor de la ruta de la DP, por el mismo lado de cada señal.

    Junto a la esquina de la isla las estaciones quedan a ~27 mm y d salta de 20 en 20: la DP solo puede dar el
    arco concéntrico (R ~180) aunque haya pasillo para abrirlo. None si el resultado rompe una regla de lado.
    """
    h, tol = 60.0, 50.0
    obst = [(px, py) for px, py, _c in pillars] + [section_to_world(s, *SEATS[q]) for s, q in (unknown or ()) if q in SEATS]
    signs = np.array(obst).reshape(-1, 2)
    r_sign = SIGN_MM / 2.0 * math.sqrt(2.0)
    bar = np.array([(a, b) for box in (_barrier_corners(parking, *(() if park_w is None else (park_w,))) if parking is not None else ())
                    for a in np.linspace(min(q[0] for q in box), max(q[0] for q in box), 3)
                    for b in np.linspace(min(q[1] for q in box), max(q[1] for q in box), 9)]).reshape(-1, 2)
    fixed = [xy[int(k) % len(xy)] for k in (lock or {})]
    if anchor is not None:
        ka = int(np.argmin(np.hypot(xy[:, 0] - anchor[0], xy[:, 1] - anchor[1])))
        fixed += [xy[(ka + j) % len(xy)] for j in range(-1, 4)]
    fixed = np.array(fixed).reshape(-1, 2)

    def uniform(p):
        c = np.vstack([p, p[:1]])
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(c, axis=0).T))])
        q = np.arange(m) * s[-1] / m
        return np.stack((np.interp(q, s, c[:, 0]), np.interp(q, s, c[:, 1])), axis=1)

    r0 = _resample(xy, prm.step_mm, direction)
    m = max(int(round(r0.length_mm / h)), 40)
    fixed0, extra_fx, frz = fixed, np.empty((0, 2)), None
    xy_dp = np.stack((r0.x, r0.y), axis=1)
    for _try in range(4 if prm.suaviza_pp_mm > 0.0 else 1):
        fixed = np.vstack((fixed0, extra_fx)).reshape(-1, 2)
        P = uniform(np.stack((r0.x, r0.y), axis=1))
        off = np.arange(-tol, tol + 1.0, 10.0)
        z = len(off) // 2
        I = np.eye(m)
        D2 = np.roll(I, -1, 0) - 2.0 * I + np.roll(I, 1, 0)
        c_req = None
        for _ in range(6):
            T = np.roll(P, -1, 0) - np.roll(P, 1, 0)
            T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-9)
            N = np.stack((T[:, 1], -T[:, 0]), axis=1)
            hd = np.repeat(np.arctan2(T[:, 0], T[:, 1])[:, None], len(off), axis=1)
            X, Y = P[:, None, 0] + off * N[:, None, 0], P[:, None, 1] + off * N[:, None, 1]
            c = _static_clearance(X, Y, hd, None)
            if len(signs):
                c = np.minimum(c, _rect_dist_pose(signs[:, 0], signs[:, 1], X, Y, hd).min(-1) - r_sign + 10.0)
            if len(bar):
                c = np.minimum(c, _rect_dist_pose(bar[:, 0], bar[:, 1], X, Y, hd).min(-1))
            if prm.suaviza_fija:
                # Antes cada iteración tomaba la holgura de la ruta YA movida como mínimo: perdía unos mm por vuelta
                # (rumbo de huella viejo, remuestreo) y en 6 iteraciones la señal pasaba de 58 a 28-33 mm (sf_s130).
                if c_req is None:
                    c_req = np.minimum(c[:, z] + prm.suaviza_extra, prm.suaviza_mm)
                ok = c >= c_req[:, None] - 0.01
                bad = ~ok[:, z]
                if bad.any():
                    # ya por debajo: ir al desplazamiento con más holgura de la fila y fijarlo ahí
                    jb = np.argmax(c[bad], axis=1)
                    ok[bad] = False
                    ok[np.flatnonzero(bad), jb] = True
            else:
                ok = c >= np.minimum(c[:, z], prm.suaviza_mm)[:, None] - 0.01
            hi = off[z + np.cumprod(ok[:, z:], axis=1).sum(axis=1) - 1]
            lo = off[z - np.cumprod(ok[:, z::-1], axis=1).sum(axis=1) + 1]
            if prm.suaviza_fija and bad.any():
                lo[bad] = hi[bad] = off[jb]
            if len(fixed):
                f = np.hypot(P[:, None, 0] - fixed[None, :, 0], P[:, None, 1] - fixed[None, :, 1]).min(1) < h
                lo[f] = hi[f] = 0.0
            A = np.vstack((D2 * N[:, 0], D2 * N[:, 1]))
            H = A.T @ A + 1e-4 * I
            g = -A.T @ np.concatenate((D2 @ P[:, 0], D2 @ P[:, 1]))
            a, act = np.zeros(m), np.zeros(m, dtype=bool)
            for _k in range(25):
                fr = ~act
                if not fr.any():
                    break
                a[fr] = np.linalg.solve(H[np.ix_(fr, fr)], g[fr] - H[np.ix_(fr, act)] @ a[act])
                out = fr & ((a > hi) | (a < lo))
                a = np.clip(a, lo, hi)
                if not out.any():
                    break
                act |= out
            P = uniform(P + a[:, None] * N)
        if prm.suaviza_pp_mm <= 0.0 or not len(signs):
            break
        # El seguidor del ESP (pure pursuit) recorta por dentro: la suavizada que gira antes en diagonal lo
        # metía en la señal de después de la esquina (gemelo sv: ac1 N/T3, ac3 N/T2, ac6 S/X2). Donde la
        # trayectoria simulada pasa más cerca de una señal que la de la DP, esa zona se queda como la DP.
        d_s = _pp_min_dist(P, prm.suaviza_pp_mm, signs)
        d_d = _pp_min_dist(xy_dp, prm.suaviza_pp_mm, signs)
        bad = np.flatnonzero(d_s < d_d - prm.suaviza_pp_tol_mm)
        if not len(bad):
            break
        near = np.hypot(xy_dp[:, None, 0] - signs[None, bad, 0], xy_dp[:, None, 1] - signs[None, bad, 1]).min(1) < prm.suaviza_pp_zona_mm
        frz_new = near if frz is None else (frz | near)
        if frz is not None and (frz_new == frz).all():
            break
        frz = frz_new
        extra_fx = xy_dp[frz]
    route = _resample(P, prm.step_mm, direction)
    dx, dy = route.x[None, :] - O[:, None, 0], route.y[None, :] - O[:, None, 1]
    d = dx * V[:, None, 0] + dy * V[:, None, 1]
    perp = np.abs(dx * V[:, None, 1] - dy * V[:, None, 0]) + np.where((d < 0.0) | (d > 1000.0 * math.sqrt(2.0)), 1e9, 0.0)
    i = perp.argmin(axis=1)
    d = d[np.arange(len(O)), i]
    for st, mask in side_rules:
        if not mask[int(np.argmin(np.abs(D - d[st])))]:
            return None
    return route, d


def plan_gap(direction: str, seats: dict, parking: str | None = None, prm: RouteParams | None = None,
             start_section: str | None = None, lock=None, anchor=None, park_w: float | None = None):
    """ROUTE_L1_GAP (vuelta 1 reactiva, como los rivales): sin DP. Centro del carril (d=500) y, en cada señal
    conocida, el punto medio del hueco libre entre su cara y la pared del lado obligatorio (isla o pared exterior),
    con rampas cosenoidales de radio ~ROUTE_L1_GAP_RAMP_R_MM. Los asientos sin ver no cuentan: al verse, replan.
    lock {estación: d} / anchor (x, y, ...) como en plan(). None si la huella no cabe (el llamador usa la DP)."""
    t0 = time.perf_counter()
    prm = prm or RouteParams()
    order = _order(direction, start_section or "N")
    secs = [_sec(nm, direction) for nm in order]
    n = prm.n_stations
    _sig, O, V, _k, _loc = _stations(secs, n)
    dsig = 4.0 * _SEC_SIGMA / n
    m_car = _HALF_W + prm.hard_clear_mm
    kn = {}   # estación -> [objetivo, mín, máx] del eje trasero
    apex = float(getattr(C, "ROUTE_L1_GAP_APEX_MM", 250.0))
    face = {}
    pillars = []
    for (sname, seat), color in seats.items():
        if sname not in order or seat not in SEATS:
            continue
        px, py = section_to_world(sname, *SEATS[seat])
        pillars.append((px, py, color))
        k = order.index(sname)
        u, d_p = secs[k].frame(px, py)
        st = int(round((k * _SEC_SIGMA + (u - 1000.0)) / dsig))
        go_in = (color == "Red") == (direction == "CW")
        wall = _LANE_MM - (PARK_BARRIER_INTO_MM if sname == parking else 0.0)   # recta del cajón: la madera es la pared
        for j in range(-2, 2):   # eje trasero: de ~150 mm antes (trompa en la señal) a ~75 mm después (cola)
            lo, hi = face.get((st + j) % n, (0.0, wall))
            face[(st + j) % n] = (lo, min(hi, d_p - SIGN_MM / 2.0)) if go_in else (max(lo, d_p + SIGN_MM / 2.0), hi)
    for i, (lo, hi) in face.items():   # punto medio del hueco libre; el intervalo deja la huella + holgura dura
        a_, b_ = lo + m_car, hi - m_car
        kn[i] = [min(max(0.5 * (lo + hi), a_), b_), a_, max(a_, b_)]
    for k in range(4):   # ápice de cada esquina; con una señal a <8 estaciones manda la señal (el ápice la abombaba)
        ka = int(round((k * _SEC_SIGMA + _LANE_MM + 0.5 * _CORNER_SIGMA) / dsig)) % n
        if all(min((ka - i) % n, (i - ka) % n) >= 8 for i in kn):
            kn[ka] = [apex, prm.d_min, _REF_D]
    for k, dv in (lock or {}).items():
        kn[int(k) % n] = [float(dv)] * 3
    if not lock and anchor is not None:
        dd = np.clip((anchor[0] - O[:, 0]) * V[:, 0] + (anchor[1] - O[:, 1]) * V[:, 1], 0.0, _LANE_MM)
        ka = int(np.argmin(np.hypot(O[:, 0] + dd * V[:, 0] - anchor[0], O[:, 1] + dd * V[:, 1] - anchor[1])))
        kn[ka] = [float(dd[ka])] * 3
    r_ramp = float(getattr(C, "ROUTE_L1_GAP_RAMP_R_MM", 400.0))
    ramp = lambda dlt: int(math.ceil(math.pi * math.sqrt(abs(dlt) * r_ramp / 2.0) / dsig))
    K = sorted(kn)
    pairs = list(zip(K, K[1:] + K[:1]))
    r_tight = 1.25 * prm.r_min_mm
    for _ in range(30):   # dos objetivos que no caben con radio r_tight: se acercan dentro de sus intervalos
        moved = False
        for a, b in pairs:
            g = int((b - a) % n) or n
            dmax = 2.0 * (g * dsig / math.pi) ** 2 / r_tight
            ex = abs(kn[b][0] - kn[a][0]) - dmax
            if ex > 1.0:
                sgn = 1.0 if kn[b][0] > kn[a][0] else -1.0
                kn[a][0] = min(max(kn[a][0] + sgn * ex / 2.0, kn[a][1]), kn[a][2])
                kn[b][0] = min(max(kn[b][0] - sgn * ex / 2.0, kn[b][1]), kn[b][2])
                moved = True
        if not moved:
            break
    d = np.full(n, _REF_D)
    for a, b in pairs:
        da, db, g = kn[a][0], kn[b][0], int((b - a) % n) or n
        d[a] = da
        ra, rb = ramp(da - _REF_D), ramp(db - _REF_D)
        if ra + rb < g:   # hay lugar para volver al centro entre las dos
            segs = ((a, ra, da, _REF_D), ((b - rb) % n, rb, _REF_D, db))
        else:
            segs = ((a, g, da, db),)
        for s0, L, v0, v1 in segs:
            for j in range(1, L):
                d[(s0 + j) % n] = v0 + (v1 - v0) * 0.5 * (1.0 - math.cos(math.pi * j / L))
    d = np.clip(d, prm.d_min, prm.d_max)
    route = _resample(O + d[:, None] * V, prm.step_mm, direction)
    # Malla no uniforme en las esquinas (a d chico las estaciones quedan a ~30 mm): la B-spline deja picos de κ de
    # ~30 mm que el pure pursuit (mira 200 mm) no ve; κ promediado en 150 mm para el radio y el perfil de velocidad.
    w = max(1, int(round(75.0 / prm.step_mm)))
    route.kappa = np.convolve(np.concatenate([route.kappa[-w:], route.kappa, route.kappa[:w]]), np.ones(2 * w + 1) / (2 * w + 1), "valid")
    rep = route.report = check(route, pillars, parking, park_w)
    clear = min(rep.get("sign_mm", 1e9), rep["wall_mm"], rep["island_mm"], rep.get("barrier_mm", 1e9))
    # la DP mide la holgura dura en su malla: check() de sus rutas da hasta ~15 mm menos (52-63 con hard 70)
    if clear < prm.hard_clear_mm - 15.0 or rep["r_min_mm"] < prm.r_min_mm:
        if os.environ.get("FOX_GAP_DEBUG"):
            print("[GAP] no cabe", {k: round(v) for k, v in rep.items()}, {k: [round(x) for x in v] for k, v in sorted(kn.items())})
        return None
    rep.update(feasible=True, gap=True, continuidad="lock" if lock else ("ancla" if anchor is not None else "libre"),
               junction_dd=0.0, solve_ms=(time.perf_counter() - t0) * 1000.0)
    route.d_stations, route.pillars, route.station_O, route.station_V, route.feasible = d, pillars, O, V, True
    return route


def station_of(route: Route, x: float, y: float) -> int:
    """Estación de la malla más cercana a (x, y)."""
    O, V = route.station_O, route.station_V
    d = np.clip(((x - O[:, 0]) * V[:, 0] + (y - O[:, 1]) * V[:, 1]), 0.0, 1000.0)
    px = O[:, 0] + d * V[:, 0]
    py = O[:, 1] + d * V[:, 1]
    return int(np.argmin(np.hypot(px - x, py - y)))


def _bspline_basis():
    B = [[], [], [], []]
    for t in np.linspace(0.0, 1.0, 16, endpoint=False):
        t2, t3 = t * t, t * t * t
        B[0].append((1 - t) ** 3 / 6.0)
        B[1].append((3 * t3 - 6 * t2 + 4) / 6.0)
        B[2].append((-3 * t3 + 3 * t2 + 3 * t + 1) / 6.0)
        B[3].append(t3 / 6.0)
    return tuple(np.array(b)[None, :, None] for b in B)


_BSPLINE = _bspline_basis()                # base de la B-spline cúbica uniforme (16 sub-puntos): constante


def _resample(xy: np.ndarray, step: float, direction: str) -> Route:
    """Polilínea cerrada -> B-spline cúbica uniforme cerrada + muestreo uniforme.

    La B-spline es C2 (curvatura continua) y queda a ~κ·h²/6 de los puntos de
    la DP (h ≈ 75 mm, R ≥ 170: < 6 mm), así que no se come la holgura.
    """
    pts = xy
    B0, B1, B2, B3 = _BSPLINE
    # p0 = pts[i-1], p2 = pts[i+1], p3 = pts[i+2] (cíclico), como el bucle por i
    P0, P1 = np.roll(pts, 1, axis=0), pts
    P2, P3 = np.roll(pts, -1, axis=0), np.roll(pts, -2, axis=0)
    sub = (B0 * P0[:, None, :] + B1 * P1[:, None, :] + B2 * P2[:, None, :] + B3 * P3[:, None, :]).reshape(-1, 2)
    seg = np.hypot(*np.diff(np.vstack([sub, sub[:1]]), axis=0).T)
    s_cum = np.concatenate([[0.0], np.cumsum(seg)])
    length = float(s_cum[-1])
    s_new = np.arange(0.0, length, step)
    sc = np.vstack([sub, sub[:1]])
    x = np.interp(s_new, s_cum, sc[:, 0])
    y = np.interp(s_new, s_cum, sc[:, 1])
    hd, kap = _heading_kappa(x, y, length / len(x))
    return Route(x, y, hd, kap, s_new, length, direction)


def _heading_kappa(x, y, ds):
    dx = (np.roll(x, -1) - np.roll(x, 1)) / (2 * ds)
    dy = (np.roll(y, -1) - np.roll(y, 1)) / (2 * ds)
    hd = np.degrees(np.arctan2(dx, dy)) % 360.0
    psi = np.radians(hd)
    dpsi = np.roll(psi, -1) - np.roll(psi, 1)
    dpsi = (dpsi + np.pi) % (2 * np.pi) - np.pi
    # rumbo crece a la derecha (0=+y, 90=+x): κ>0 = giro a la derecha
    kap = dpsi / (2 * ds)
    return hd, kap


_CLUSTER_CACHE: dict = {}          # clave -> [(puntos, centro, radio)] de señales y maderas para check()


def _clusters(key, make):
    v = _CLUSTER_CACHE.get(key)
    if v is None:
        v = []
        for pts in make():
            c = pts.mean(axis=0)
            v.append((pts, c, float(np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]).max())))
        if len(_CLUSTER_CACHE) > 512:          # los extra del arranque ciego traen posiciones sueltas
            _CLUSTER_CACHE.clear()
        _CLUSTER_CACHE[key] = v
    return v


def _min_rect_dist(clusters, x, y, hd_rad, fx, fy):
    """min de _rect_dist_pose sobre varios grupos (puntos, centro, radio); descarta las poses
    que, por cota de círculos, no pueden dar el mínimo (mismo valor exacto)."""
    lon_c = (_FRONT_MM - _REAR_MM) / 2.0
    hl = (_FRONT_MM + _REAR_MM) / 2.0
    R, r_in = math.hypot(hl, _HALF_W), min(hl, _HALF_W)
    xc, yc = x + fx * lon_c, y + fy * lon_c
    best = np.inf
    for pts, c, rc in clusters:
        dc = np.hypot(xc - c[0], yc - c[1])
        ub = float(dc.min()) + rc - r_in            # algún punto del grupo queda a ≤ ub
        k = np.flatnonzero(dc - R - rc <= ub + 1.0)  # poses que pueden quedar por debajo
        best = min(best, float(_rect_dist_pose(pts[:, 0], pts[:, 1], x[k], y[k], hd_rad[k], fx[k], fy[k]).min()))
    return best


def check(route: Route, pillars, parking: str | None, park_w: float | None = None) -> dict:
    """Holguras mínimas de la huella sobre la ruta (mm) y curvatura máxima."""
    x, y = route.x, route.y
    hd = np.radians(route.heading_deg)
    fx, fy = np.sin(hd), np.cos(hd)
    rep = {}
    if pillars:
        cl = [g for px, py, _c in pillars for g in _clusters(("sq", px, py), lambda: [_square_pts(px, py, SIGN_MM / 2.0, 7)])]
        rep["sign_mm"] = _min_rect_dist(cl, x, y, hd, fx, fy)
    cs = _corners_pose(x, y, hd, fx, fy)
    rep["wall_mm"] = float(OUTER_HALF_MM - np.max([np.maximum(np.abs(cx), np.abs(cy)) for cx, cy in cs]))
    rep["island_mm"] = float(_static_clearance(x, y, hd, None, fx, fy).min())
    if parking is not None:
        def boxes():
            out = []
            for box in _barrier_corners(parking, *(() if park_w is None else (park_w,))):
                xs = [p[0] for p in box]
                ys = [p[1] for p in box]
                out.append(np.array([(a, b) for a in np.linspace(min(xs), max(xs), 4) for b in np.linspace(min(ys), max(ys), 12)]))
            return out
        rep["barrier_mm"] = _min_rect_dist(_clusters(("bar", parking, park_w), boxes), x, y, hd, fx, fy)
    rep["kappa_max"] = float(np.abs(route.kappa).max())
    rep["r_min_mm"] = float(1.0 / max(rep["kappa_max"], 1e-9))
    rep["length_mm"] = route.length_mm
    return rep


# ── Seguidor ───────────────────────────────────────────────────────────────


class RouteFollower:
    """Pure pursuit sobre la ruta, con la pose del eje trasero (mm, grados)."""

    def __init__(self, route: Route, lookahead_mm: float = 200.0,
                 wheelbase_mm: float = C.WHEELBASE_MM):
        self.route = route
        self.L = lookahead_mm
        self.W = wheelbase_mm
        self.i = -1
        self.last_target = None
        self.cte = 0.0

    def reset(self) -> None:
        self.i = -1

    def _nearest(self, x, y, heading_deg):
        r = self.route
        n = len(r.x)
        if self.i < 0:
            d2 = (r.x - x) ** 2 + (r.y - y) ** 2
            err = np.abs((r.heading_deg - heading_deg + 180.0) % 360.0 - 180.0)
            d2 = d2 + np.where(err > 70.0, 1e12, 0.0)
            self.i = int(np.argmin(d2))
            return self.i
        win = (self.i + np.arange(-5, 60)) % n
        d2 = (r.x[win] - x) ** 2 + (r.y[win] - y) ** 2
        self.i = int(win[np.argmin(d2)])
        return self.i

    def steer(self, x: float, y: float, heading_deg: float) -> float:
        """Ángulo de RUEDA (deg), + = derecha."""
        r = self.route
        n = len(r.x)
        i = self._nearest(x, y, heading_deg)
        step = r.length_mm / n
        j = (i + int(round(self.L / step))) % n
        ls = getattr(C, "ROUTE_LOOKAHEAD_STRAIGHT_MM", None)
        if ls and ls > self.L:
            # recta (rumbo casi igual hasta ls): mirar más lejos baja la ganancia y la oscilación
            j2 = (i + int(round(ls / step))) % n
            dh = (r.heading_deg[j2] - r.heading_deg[i] + 180.0) % 360.0 - 180.0
            if abs(dh) < float(getattr(C, "ROUTE_LOOKAHEAD_STRAIGHT_DEG", 6.0)):
                j = j2
        tx, ty = r.x[j], r.y[j]
        self.last_target = (float(tx), float(ty))
        h = math.radians(heading_deg)
        dx, dy = tx - x, ty - y
        fwd = dx * math.sin(h) + dy * math.cos(h)
        right = dx * math.cos(h) - dy * math.sin(h)
        ld2 = max(fwd * fwd + right * right, 1.0)
        hx, hy = math.sin(math.radians(r.heading_deg[i])), math.cos(math.radians(r.heading_deg[i]))
        ex, ey = x - r.x[i], y - r.y[i]
        self.cte = ex * hy - ey * hx                 # + = carro a la derecha de la ruta
        kappa = 2.0 * right / ld2
        return math.degrees(math.atan(self.W * kappa))
