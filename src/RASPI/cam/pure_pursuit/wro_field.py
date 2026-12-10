"""
Pista del Obstacle Challenge, WRO 2026 Future Engineers.

Medidas del reglamento (WRO-2026-Future-Engineers-Self-Driving-Cars):
  - Tapete de juego 3000 × 3000 mm, sin contar el grosor de la pared exterior.
  - Reto de obstáculos: pasillo siempre 1000 mm. La isla interior queda
    de 1000 × 1000 mm (pared interior a 1000 mm del borde exterior).
  - Cuatro rectas y cuatro esquinas. Cada recta es el tramo central de
    1000 mm de cada lado.
  - Señal: paralelepípedo 50 × 50 × 100 mm. Rojo se pasa por la derecha,
    verde por la izquierda. Hasta 7 de cada color.
  - Cajón: dos maderas magenta 200 × 20 × 100 mm. El largo libre es
    1.5 × el largo del robot (176 mm → 264 mm). En el programa oficial
    de 2024 ese hueco está fijo en 300 mm; aquí se usa el reglamento 2026.

Asientos y cartas: el reglamento describe el sorteo (moneda + 36 cartas)
pero las figuras no traen coordenadas. Las coordenadas y el contenido de
las 36 cartas salen del programa oficial
World-Robot-Olympiad-Association/fe-randomization-app (1 px = 1 mm):
  - Asientos T1 T2 T3 T4 X1 X2 en cada recta.
  - Una recta lleva solo X2 (carta 9 verde o 10 roja), otra una de las
    parejas mixtas 22/23/28/29 (required_obstacles_sets) y las otras dos
    cartas al azar. Se re-sortea hasta que |verdes - rojas| <= 1 y haya
    al menos 5 señales.
  - En la recta del cajón no puede haber señal en T3, T4 ni X2
    (forbidden_intersections_in_parking_section): solo entran las cartas
    1-6 y 25-30, todas en la fila interior. Es lo mismo que la figura 8e
    del reglamento describe como "las señales se acercan a la pared
    interior"; el programa oficial no corre ninguna.
  - El reglamento 2026 pone el cajón en la recta de salida. Las zonas de
    salida de obstáculos son Z3 y Z4 (entre las dos filas), cada una con
    asientos que no pueden estar ocupados enfrente del carro según el
    sentido (forbidden_intersections_in_start_zone).

Cintas, figura 11 del reglamento 2026 (no están en las rectas):
  - Dos por esquina, 20 mm, salen de la esquina de la isla.
  - En el noreste, azul a 30° del este y naranja a 60°. Las otras
    tres esquinas son ese mismo dibujo girado 90°.
  - Terminan 50 mm antes de la pared exterior (la cota de esa figura).
  - En sentido horario se cruza primero la naranja y después la azul; en
    antihorario al revés (open.py de ANTi decide el sentido así).
"""

from __future__ import annotations

import math
import os
import random
from dataclasses import dataclass, field

from . import config as _C

# Tapete, origen en el centro. +x este, +y norte. Milímetros.
MAT_MM = 3000.0
OUTER_HALF_MM = MAT_MM / 2.0          # 1500, borde interior de la pared exterior
CORRIDOR_MM = 1000.0                  # reto de obstáculos
INNER_HALF_MM = OUTER_HALF_MM - CORRIDOR_MM  # 500

SIGN_MM = 50.0                        # 13.19
LINE_MM = 20.0                        # 13.9
PARK_BARRIER_THICK_MM = 20.0
PARK_BARRIER_INTO_MM = 200.0          # los 20 cm de la madera, hacia el pasillo
PARK_GAP_MM = 1.5 * _C.ROBOT_LENGTH_MM  # separación nominal que usa la Pi
# El programa oficial pone el cajón al inicio de la recta (w = 1000), pero los
# jueces lo pueden mover a lo largo de la recta, pegado a la pared exterior
# (pasó en el nacional 2026). w0 = cara de atrás de la primera madera.
PARK_LEN_MM = 2.0 * PARK_BARRIER_THICK_MM + PARK_GAP_MM
# Reglamento: en la orilla el hueco del cajón empieza en la línea de la recta y la
# madera queda afuera (su grosor no cuenta), así que w0 va de 980 a 1716.
PARK_W_MIN = 1000.0 - PARK_BARRIER_THICK_MM
PARK_W_MAX = 2000.0 - PARK_GAP_MM - PARK_BARRIER_THICK_MM   # 1716 con el carro de 176

# Coordenadas de una recta norte, como el programa oficial:
# (h, w) con h = mm desde el borde exterior y w = mm desde el oeste del tapete.
_FIRST = 400.0
_SECOND = 600.0
_LEFT = 1000.0
_MID = 1500.0
_RIGHT = 2000.0

SEATS = {
    "T4": (_FIRST, _LEFT),
    "X2": (_FIRST, _MID),
    "T3": (_FIRST, _RIGHT),
    "T2": (_SECOND, _LEFT),
    "X1": (_SECOND, _MID),
    "T1": (_SECOND, _RIGHT),
}

# 36 cartas del reglamento. Los duplicados (14/16, 15/17, …) están a propósito.
# Cada carta es una lista de (asiento, color).
_G, _R = "Green", "Red"
CARDS: list[list[tuple[str, str]]] = [
    [("T1", _G)],                          # 1
    [("T1", _R)],                          # 2
    [("X1", _G)],                          # 3
    [("X1", _R)],                          # 4
    [("T2", _G)],                          # 5
    [("T2", _R)],                          # 6
    [("T3", _G)],                          # 7
    [("T3", _R)],                          # 8
    [("X2", _G)],                          # 9  — señal única verde
    [("X2", _R)],                          # 10 — señal única roja
    [("T4", _G)],                          # 11
    [("T4", _R)],                          # 12
    [("T3", _G), ("T2", _G)],              # 13
    [("T3", _G), ("T2", _R)],              # 14
    [("T3", _R), ("T2", _G)],              # 15
    [("T3", _G), ("T2", _R)],              # 16 duplicada
    [("T3", _R), ("T2", _G)],              # 17 duplicada
    [("T3", _R), ("T2", _R)],              # 18
    [("T1", _G), ("T4", _G)],              # 19
    [("T1", _G), ("T4", _R)],              # 20
    [("T1", _R), ("T4", _G)],              # 21
    [("T1", _G), ("T4", _R)],              # 22 duplicada
    [("T1", _R), ("T4", _G)],              # 23 duplicada
    [("T1", _R), ("T4", _R)],              # 24
    [("T1", _G), ("T2", _G)],              # 25
    [("T1", _G), ("T2", _R)],              # 26
    [("T1", _R), ("T2", _G)],              # 27
    [("T1", _G), ("T2", _R)],              # 28 duplicada
    [("T1", _R), ("T2", _G)],              # 29 duplicada
    [("T1", _R), ("T2", _R)],              # 30
    [("T3", _G), ("T4", _G)],              # 31
    [("T3", _G), ("T4", _R)],              # 32
    [("T3", _R), ("T4", _G)],              # 33
    [("T3", _G), ("T4", _R)],              # 34 duplicada
    [("T3", _R), ("T4", _G)],              # 35 duplicada
    [("T3", _R), ("T4", _R)],              # 36
]
assert len(CARDS) == 36
CARD_SINGLE_GREEN = 9
CARD_SINGLE_RED = 10

# Orden horario alrededor de la isla.
SECTIONS_CW = ("N", "E", "S", "W")


def _square(half: float):
    return [
        (half, -half),
        (half, half),
        (-half, half),
        (-half, -half),
    ]


def section_to_world(section: str, h: float, w: float) -> tuple[float, float]:
    """(h, w) de la recta norte del programa oficial → mm del tapete."""
    if section == "N":
        return w - OUTER_HALF_MM, OUTER_HALF_MM - h
    if section == "S":
        return OUTER_HALF_MM - w, h - OUTER_HALF_MM
    if section == "E":
        return OUTER_HALF_MM - h, OUTER_HALF_MM - w
    if section == "W":
        return h - OUTER_HALF_MM, w - OUTER_HALF_MM
    raise ValueError(section)


def world_to_section(section: str, x: float, y: float) -> tuple[float, float]:
    """Inversa de section_to_world: mm del tapete -> (h, w) de esa recta."""
    if section == "N":
        return OUTER_HALF_MM - y, x + OUTER_HALF_MM
    if section == "S":
        return y + OUTER_HALF_MM, OUTER_HALF_MM - x
    if section == "E":
        return OUTER_HALF_MM - x, OUTER_HALF_MM - y
    if section == "W":
        return x + OUTER_HALF_MM, y + OUTER_HALF_MM
    raise ValueError(section)


def w_axis(section: str) -> tuple[float, float]:
    """Vector unitario del tapete en el que crece w en esa recta."""
    return {"N": (1.0, 0.0), "S": (-1.0, 0.0), "E": (0.0, -1.0), "W": (0.0, 1.0)}[section]


@dataclass
class Sign:
    x: float
    y: float
    color: str          # "Red" | "Green"
    section: str
    seat: str
    height_mm: float | None = None
    original_color: str | None = None

    @property
    def driving_color(self):
        return self.original_color or self.color


@dataclass
class Field:
    seed: int
    direction: str      # "CW" | "CCW"
    single_section: str
    parking_section: str
    cards: dict         # section -> número de carta (1..36)
    signs: list[Sign] = field(default_factory=list)
    barriers: list[list[tuple[float, float]]] = field(default_factory=list)
    start_x: float = 0.0
    start_y: float = 0.0
    start_heading: float = 0.0
    start_mode: str = "centro"   # "centro" | "cajon" | "Z3" | "Z4"
    parking_w: float = 1000.0    # w0 del cajón (cara de atrás de la primera madera)

    @property
    def outer(self):
        return _square(OUTER_HALF_MM)

    @property
    def inner(self):
        return _square(INNER_HALF_MM)

    def summary(self) -> str:
        lines = [
            f"Obstacle Challenge  semilla {self.seed}  sentido {self.direction}",
            f"  señal única en {self.single_section} "
            f"(carta {self.cards[self.single_section]}, asiento X2)",
        ]
        for sec in SECTIONS_CW:
            seats = ", ".join(
                f"{s.seat} {s.color}" for s in self.signs if s.section == sec
            ) or "—"
            mark = "  [cajón]" if sec == self.parking_section else ""
            lines.append(f"  recta {sec}: carta {self.cards[sec]} → {seats}{mark}")
        lines.append(
            f"  arranque en recta {self.parking_section}, {self.start_mode}, "
            f"heading {self.start_heading:.0f}°, cajón en w={self.parking_w:.0f}"
        )
        return "\n".join(lines)


def _heading(section: str, direction: str) -> float:
    """Grados. 0 = +y, 90 = +x, igual que el twin. Horario = avanzar en +w."""
    cw = {
        "N": 90.0,
        "E": 180.0,
        "S": 270.0,
        "W": 0.0,
    }
    h = cw[section]
    return h if direction == "CW" else (h + 180.0) % 360.0


# Centro del chasis respecto al eje trasero (180 de largo, 33.5 de voladizo).
# Fuente única: config.py (56.5 con las medidas actuales).
_CAR_CENTER_AHEAD_OF_REAR_MM = _C.ROBOT_LENGTH_MM / 2.0 - _C.REAR_OVERHANG_MM

# Zonas de salida del programa oficial, (h0, w0, h1, w1) en la recta norte.
START_ZONES = {
    "Z3": (_FIRST, _MID, _SECOND, _RIGHT),
    "Z4": (_FIRST, _LEFT, _SECOND, _MID),
}
# Asientos que quedarían enfrente del carro en cada zona.
START_ZONE_FORBIDDEN = {
    "CW": {"Z3": ("T1", "T3"), "Z4": ("X1", "X2")},
    "CCW": {"Z3": ("X1", "X2"), "Z4": ("T2", "T4")},
}
PARKING_FORBIDDEN_SEATS = ("T3", "T4", "X2")
# Corregido 2026-10-12: la app oficial usa required_obstacles_sets = [21,22,27,28]
# como ÍNDICES de su lista deduplicada de 32 → cartas 26, 27, 32, 33.
# El port anterior los tomó como número de carta en la lista de 36.
REQUIRED_CARDS = (26, 27, 32, 33)


def _rear_axle_at_center(section: str, direction: str, h: float, w: float) -> tuple[float, float]:
    """Eje trasero con el centro del chasis en (h, w), mirando en el sentido de carrera."""
    dw = _CAR_CENTER_AHEAD_OF_REAR_MM if direction == "CW" else -_CAR_CENTER_AHEAD_OF_REAR_MM
    return section_to_world(section, h, w - dw)


# Arranque en el cajón (así lo pone el equipo): el costado del carro al ras del
# borde INTERIOR del cajón (las puntas de las maderas, del lado del carril por
# donde sale), 2 mm adentro; la cola a 5 mm de la madera de atrás. Antes iba a
# 12 mm de la pared exterior.
STALL_SIDE_GAP_MM = 2.0
STALL_TAIL_GAP_MM = 5.0


def stall_start_xy(section: str, direction: str, w0: float = _LEFT, *,
                   gap_mm: float = PARK_GAP_MM,
                   tail_mm: float = STALL_TAIL_GAP_MM) -> tuple[float, float]:
    """Eje trasero del arranque en el cajón. Fuente única: el twin (randomize
    start="cajon") y el ancla del mapa digital (digital_map._stall_xy).
    w0: w de la cara de atrás de la primera madera (ver PARK_W_MIN/MAX)."""
    half_len = _C.ROBOT_LENGTH_MM / 2.0
    h_center = PARK_BARRIER_INTO_MM - STALL_SIDE_GAP_MM - _C.ROBOT_WIDTH_MM / 2.0
    rear_face = w0 + PARK_BARRIER_THICK_MM
    front_face = rear_face + gap_mm
    if direction == "CW":
        w_center = (rear_face + tail_mm) + half_len
    else:
        w_center = (front_face - tail_mm) - half_len
    return _rear_axle_at_center(section, direction, h_center, w_center)


def _start_of(section: str) -> tuple[float, float]:
    return {
        "N": (0.0, 1000.0),
        "E": (1000.0, 0.0),
        "S": (0.0, -1000.0),
        "W": (-1000.0, 0.0),
    }[section]


def _barrier_corners(section: str, w0: float = _LEFT, *, gap_mm: float = PARK_GAP_MM) -> list[list[tuple[float, float]]]:
    """Dos maderas pegadas a la pared exterior; la primera empieza en w0 (por
    defecto el radio izquierdo de la recta, como el programa oficial)."""
    t = PARK_BARRIER_THICK_MM
    into = PARK_BARRIER_INTO_MM
    left = w0
    boxes = [
        (0.0, left, into, left + t),
        (0.0, left + t + gap_mm, into, left + t + gap_mm + t),
    ]
    out = []
    for h0, w0, h1, w1 in boxes:
        corners = [
            section_to_world(section, h0, w0),
            section_to_world(section, h0, w1),
            section_to_world(section, h1, w1),
            section_to_world(section, h1, w0),
        ]
        out.append(corners)
    return out


# Figura 11. Ángulo 0 = este, 90 = norte. En el noreste el azul queda a 30°
# y el naranja a 60°; el resto sale de girar esa esquina. Yendo en sentido
# horario (al este por la recta norte) se cruza primero la naranja.
_CORNER_LINES = (
    (( INNER_HALF_MM,  INNER_HALF_MM),  30.0,  60.0),
    ((-INNER_HALF_MM,  INNER_HALF_MM), 120.0, 150.0),
    ((-INNER_HALF_MM, -INNER_HALF_MM), -150.0, -120.0),
    (( INNER_HALF_MM, -INNER_HALF_MM),  -60.0,  -30.0),
)
# La figura deja 50 mm entre la punta de la cinta y la pared exterior.
_LINE_END_GAP_MM = 50.0


def _ray_to_outer(x, y, ang_deg):
    inset = OUTER_HALF_MM - _LINE_END_GAP_MM
    ang = math.radians(ang_deg)
    dx, dy = math.cos(ang), math.sin(ang)
    hits = []
    if abs(dx) > 1e-9:
        for wall in (inset, -inset):
            t = (wall - x) / dx
            if t > 0 and abs(y + t * dy) <= inset + 1e-6:
                hits.append(t)
    if abs(dy) > 1e-9:
        for wall in (inset, -inset):
            t = (wall - y) / dy
            if t > 0 and abs(x + t * dx) <= inset + 1e-6:
                hits.append(t)
    t = min(hits)
    return ((x, y), (x + t * dx, y + t * dy))


def orange_segments():
    """Cinta naranja de cada esquina. Figura 11 del reglamento 2026."""
    return [_ray_to_outer(xy[0], xy[1], ang_o) for xy, _ang_b, ang_o in _CORNER_LINES]


def blue_segments():
    """Cinta azul de cada esquina. Figura 11 del reglamento 2026."""
    return [_ray_to_outer(xy[0], xy[1], ang_b) for xy, ang_b, _ang_o in _CORNER_LINES]


def _card_seats(number: int) -> list[str]:
    return [seat for seat, _color in CARDS[number - 1]]


def _valid_zones(number: int, direction: str) -> list[str]:
    seats = set(_card_seats(number))
    return [z for z, bad in START_ZONE_FORBIDDEN[direction].items() if not seats & set(bad)]


def park_w_of(seed: int, park_pos, *, gap_mm: float = PARK_GAP_MM) -> float:
    """w0 del cajón: None/"fijo" = el del programa oficial (1000); "random" =
    uniforme en la recta con su propio Random (el sorteo de señales de la
    semilla no cambia); un número = ese w0 (se recorta al rango válido)."""
    if park_pos is None or str(park_pos).strip().lower() in ("", "fijo", "fixed", "none"):
        return PARK_W_MIN
    w_max = PARK_W_MAX + (PARK_GAP_MM - gap_mm)
    if str(park_pos).strip().lower() in ("random", "aleatorio", "azar"):
        return round(random.Random(f"{seed}-cajon").uniform(PARK_W_MIN, w_max), 1)
    return min(w_max, max(PARK_W_MIN, float(park_pos)))


def randomize(seed: int | None = None, start: str = "centro", park_pos=None) -> Field:
    """Sorteo como randomize_and_draw_layout_for_obstacle del programa oficial.

    start: "centro" (eje trasero en el centro de la recta del cajón, sobre la
    línea media), "cajon" (estacionado dentro del cajón, paralelo a la pared
    exterior), "Z3" / "Z4" (centro del chasis en esa zona) o "zona" (una de
    las dos que el sorteo permite, al azar).
    park_pos: dónde va el cajón a lo largo de la recta (ver park_w_of).
    """
    rng = random.Random(seed)
    used_seed = seed if seed is not None else rng.randrange(1, 10_000_000)
    if seed is None:
        # El randrange ya movió el Random; se regenera con la semilla guardada
        # para que --seed N reproduzca el mismo sorteo.
        return randomize(used_seed, start=start, park_pos=park_pos)
    # Geometría física del campo simulado. La Pi sigue usando el cajón nominal.
    gap_mm = float(os.environ.get("TWIN_PARK_GAP_MM") or PARK_GAP_MM)
    tail_mm = float(os.environ.get("TWIN_STALL_TAIL_MM") or STALL_TAIL_GAP_MM)
    forced_direction = os.environ.get("TWIN_FIELD_DIR")
    if forced_direction and forced_direction not in ("CW", "CCW"):
        raise ValueError("TWIN_FIELD_DIR debe ser CW o CCW")
    park_w = park_w_of(used_seed, park_pos, gap_mm=gap_mm)

    while True:
        direction = rng.choice(("CW", "CCW"))
        direction = forced_direction or direction
        single_color = rng.choice((_G, _R))
        single_card = CARD_SINGLE_GREEN if single_color == _G else CARD_SINGLE_RED
        required = rng.choice(REQUIRED_CARDS)
        pool = [i for i in range(1, 37) if i not in (single_card, required)]
        o1 = rng.choice(pool)
        o2 = rng.choice([i for i in pool if i != o1])
        numbers = [single_card, required, o1, o2]

        colors = [c for n in numbers for _s, c in CARDS[n - 1]]
        greens, reds = colors.count(_G), colors.count(_R)
        if abs(greens - reds) > 1 or len(colors) < 5:
            continue
        if not any(_valid_zones(n, direction) for n in numbers):
            continue
        sections = list(SECTIONS_CW)
        rng.shuffle(sections)
        cards = dict(zip(sections, numbers))
        # 2026: el cajón va en la recta de salida.
        parking_ok = [
            sec for sec, n in cards.items()
            if not set(_card_seats(n)) & set(PARKING_FORBIDDEN_SEATS)
        ]
        if start in ("zona", "Z3", "Z4"):
            parking_ok = [
                sec for sec in parking_ok
                if (start == "zona" and _valid_zones(cards[sec], direction))
                or start in _valid_zones(cards[sec], direction)
            ]
        if parking_ok:
            break

    parking = rng.choice(parking_ok)
    single = next(sec for sec, n in cards.items() if n == single_card)

    signs: list[Sign] = []
    for sec, number in cards.items():
        for seat, color in CARDS[number - 1]:
            h, w = SEATS[seat]
            x, y = section_to_world(sec, h, w)
            signs.append(Sign(x, y, color, sec, seat))

    heading = _heading(parking, direction)
    if start == "centro":
        sx, sy = _start_of(parking)
        mode = "centro"
    elif start == "cajon":
        sx, sy = stall_start_xy(parking, direction, park_w, gap_mm=gap_mm, tail_mm=tail_mm)
        mode = "cajon"
    elif start in ("zona", "Z3", "Z4"):
        zone = start if start != "zona" else rng.choice(_valid_zones(cards[parking], direction))
        h0, w0, h1, w1 = START_ZONES[zone]
        sx, sy = _rear_axle_at_center(parking, direction, (h0 + h1) / 2.0, (w0 + w1) / 2.0)
        mode = zone
    else:
        raise ValueError(f"start desconocido: {start}")

    return Field(
        seed=used_seed,
        direction=direction,
        single_section=single,
        parking_section=parking,
        cards=cards,
        signs=signs,
        barriers=_barrier_corners(parking, park_w, gap_mm=gap_mm),
        start_x=sx,
        start_y=sy,
        start_heading=heading,
        start_mode=mode,
        parking_w=park_w,
    )


def layout_field(spec: str, start: str = "cajon") -> Field:
    """Como _layout_field; TWIN_PARK_GAP_MM / TWIN_STALL_TAIL_MM = cajón medido en las corridas reales
    (tB≈35, tF≈129 al arrancar -> hueco ~295, cola a ~36 de la madera)."""
    import os
    g = globals()
    saved = (g["PARK_GAP_MM"], g["STALL_TAIL_GAP_MM"], g["STALL_SIDE_GAP_MM"])
    # shortcut: cambia solo la pista del gemelo mientras se arma el Field (la Pi sigue creyendo el valor del
    # reglamento, como el carro real); si se vuelve permanente, pasar el hueco como argumento.
    g["PARK_GAP_MM"] = float(os.environ.get("TWIN_PARK_GAP_MM") or saved[0])
    g["STALL_TAIL_GAP_MM"] = float(os.environ.get("TWIN_STALL_TAIL_MM") or saved[1])
    g["STALL_SIDE_GAP_MM"] = float(os.environ.get("TWIN_STALL_SIDE_MM") or saved[2])
    try:
        return _layout_field(spec, start)
    finally:
        g["PARK_GAP_MM"], g["STALL_TAIL_GAP_MM"], g["STALL_SIDE_GAP_MM"] = saved


def _layout_field(spec: str, start: str = "cajon") -> Field:
    """Acomodo fijo de una corrida real: "CCW W 1050 E/T2:R,S/T4:G,..." (sentido, cajón, w0, señales)."""
    direction, parking, w0, signs_txt = spec.split()
    park_w = float(w0)
    signs = []
    for item in signs_txt.split(","):
        sec_seat, c = item.split(":")
        sec, seat = sec_seat.split("/")
        x, y = section_to_world(sec, *SEATS[seat])
        signs.append(Sign(x, y, _G if c.upper().startswith("G") else _R, sec, seat))
    # TWIN_PARK_GAP_MM / TWIN_STALL_TAIL_MM: el cajón físico del gemelo (la Pi sigue con PARK_GAP_MM). Se pasan como
    # argumento: el valor por defecto de _barrier_corners/stall_start_xy se fija al importar y el parche de globales de
    # layout_field no los alcanzaba (12-09: TWIN_PARK_GAP_MM=270 con TWIN_LAYOUT dejaba el hueco en 264).
    gap = float(os.environ.get("TWIN_PARK_GAP_MM") or PARK_GAP_MM)
    tail = float(os.environ.get("TWIN_STALL_TAIL_MM") or STALL_TAIL_GAP_MM)
    if start == "cajon":
        sx, sy = stall_start_xy(parking, direction, park_w, gap_mm=gap, tail_mm=tail)
    else:
        sx, sy = _start_of(parking)
    return Field(seed=0, direction=direction, single_section=parking, parking_section=parking, cards={},
                 signs=signs, barriers=_barrier_corners(parking, park_w, gap_mm=gap), start_x=sx, start_y=sy,
                 start_heading=_heading(parking, direction), start_mode=start, parking_w=park_w)


def surprise_candidates(field: Field) -> list[int]:
    """Índices elegibles: excluye la primera señal por orden de recorrido.

    El orden es el de las rectas y su coordenada longitudinal desde el arranque;
    si dos señales comparten la primera columna, se excluyen ambas (empate).
    """
    order = list(SECTIONS_CW)
    if field.direction == "CCW":
        order.reverse()
    first_section = order.index(field.parking_section)
    order = order[first_section:] + order[:first_section]
    start_heading = math.radians(_heading(field.parking_section, field.direction))
    start_along = field.start_x*math.sin(start_heading)+field.start_y*math.cos(start_heading)
    progress = []
    for i, sign in enumerate(field.signs):
        hs = math.radians(_heading(sign.section, field.direction))
        along = sign.x*math.sin(hs)+sign.y*math.cos(hs)
        distance = (order.index(sign.section)*MAT_MM+along-start_along) % (4*MAT_MM)
        progress.append((distance, i))
    if not progress:
        return []
    first = min(d for d, _ in progress)
    return [i for d, i in progress if d > first+1e-6]


def with_surprise(field: Field, index: int, height_mm: int) -> Field:
    """Copia del campo con una sola señal modificada, después del sorteo normal."""
    from dataclasses import replace
    if height_mm not in (50, 150):
        raise ValueError("altura sorpresa debe ser 50 o 150 mm")
    if any(s.original_color is not None for s in field.signs):
        raise ValueError("solo puede haber una señal sorpresa")
    if index not in surprise_candidates(field):
        raise ValueError("la primera señal no puede ser la señal sorpresa")
    signs = list(field.signs)
    sign = signs[index]
    signs[index] = replace(sign, color="Green" if sign.color == "Red" else "Red",
                           original_color=sign.color, height_mm=float(height_mm))
    return replace(field, signs=signs)
