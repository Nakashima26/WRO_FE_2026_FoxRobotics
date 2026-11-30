"""Reglas de lado en el final (solo la señal de entrada de la recta del cajón) y provisionales que no vacían asientos."""
import json
from pathlib import Path
from types import SimpleNamespace

from pure_pursuit import config as C
from pure_pursuit import route_mode as RM
from pure_pursuit.wro_field import SEATS, section_to_world


def _carrera(monkeypatch):
    for key, value in json.loads(Path(C.__file__).with_name("carrera.json").read_text()).items():
        if hasattr(C, key):
            monkeypatch.setattr(C, key, value)


def test_final_527_lejana_por_la_pared_sin_pgn(monkeypatch):
    """orillas527/528: CCW, cajón W@1000; W/T1 verde (entrada) y W/T2 verde a la altura de la madera 2."""
    _carrera(monkeypatch)
    seats = {("W", "T1"): "Green", ("W", "T2"): "Green", ("N", "T1"): "Red", ("E", "T2"): "Green", ("S", "T3"): "Red"}
    entry, free = RM._final_box(seats, "W", "CCW")
    assert entry is not None and entry[1] == "Green"   # T1 es la entrada en CCW
    assert free == {("W", "T2")}
    dm = SimpleNamespace(parking="W", direction="CCW", confirmed=seats)
    assert RM._park_far_blocking_along(dm) is not None   # sin la regla del final, verde lejana en CCW manda pgn
    assert RM._park_far_blocking_along(dm, free) is None

    mode = RM.RouteMode()
    _, empty = mode._resolved(dm)
    unk = [k for k in mode._all_seats() if k not in seats and k not in empty]
    pk = RM._stall_far_along("W", "CCW", 1000)
    hug = (float(C.ROUTE_FINAL_D_MM), pk - 304.0 - float(C.ROUTE_FINAL_LEAD_MM), pk, float(C.ROUTE_FINAL_W))
    plan = {k: ("Red" if k in free else v) for k, v in seats.items()}   # lado de la pared en CCW
    route, _, _ = mode._solve_plan("CCW", plan, "W", unk, None, None, 1000, None, hug, fb=None, tc=12)
    assert route.report["feasible"]
    _, d_t2 = RM.RR._sec("W", "CCW").frame(*section_to_world("W", *SEATS["T2"]))
    k = RM.RR.station_of(route, *section_to_world("W", *SEATS["T2"]))
    assert route.d_stations[k] > d_t2   # sigue en la línea de la pared, no por dentro de T2
    k1 = RM.RR.station_of(route, *section_to_world("W", *SEATS["T1"]))
    _, d_t1 = RM.RR._sec("W", "CCW").frame(*section_to_world("W", *SEATS["T1"]))
    assert route.d_stations[k1] < d_t1  # la entrada verde se sigue pasando por dentro


def test_final_530_solo_x1_sin_lado_sin_pgn(monkeypatch):
    """orillas530: CCW, cajón W@1000, solo W/X1 verde: la entrada (T1) está vacía, X1 va por la pared y sin pgn."""
    _carrera(monkeypatch)
    seats = {("W", "X1"): "Green", ("N", "X1"): "Green", ("E", "X1"): "Green", ("S", "X1"): "Green"}
    entry, free = RM._final_box(seats, "W", "CCW")
    assert entry is None and free == {("W", "X1")}
    dm = SimpleNamespace(parking="W", direction="CCW", confirmed=seats)
    assert RM._park_far_blocking_along(dm, free) is None
    entry, free = RM._final_box({("W", "T2"): "Red", ("W", "X1"): "Green"}, "W", "CW")
    assert entry == (entry[0], "Red") and free == {("W", "X1")}   # T2 es la entrada en CW


def test_provisional_mal_leido_no_vacia_t1():
    """Dos votos verdes de E/T4 caen en E/X1: el provisional no vacía E/T1 (sigue desconocido, se esquiva y frena)."""
    mode = RM.RouteMode()
    dm = SimpleNamespace(row_candidates=lambda sec, seat, col, tol: [seat])
    ghosts, half = mode._half_seen(dm, {}, set(), {("E", "X1"): "Green"}, set())
    assert ghosts == {}
    assert half == {("E", "X1")}
