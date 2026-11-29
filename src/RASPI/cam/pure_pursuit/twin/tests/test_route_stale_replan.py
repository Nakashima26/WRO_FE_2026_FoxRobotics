import json
from pathlib import Path
from types import SimpleNamespace

from pure_pursuit import config as C
from pure_pursuit import route_mode as RM


def test_replan_infactible_por_color_congelado(monkeypatch):
    carrera = Path(C.__file__).with_name("carrera.json")
    for key, value in json.loads(carrera.read_text()).items():
        if hasattr(C, key):
            monkeypatch.setattr(C, key, value)
    mode = RM.RouteMode()
    confirmed = {("S", "T2"): "Red", ("S", "T3"): "Green",
                 ("W", "T2"): "Red", ("E", "T2"): "Green"}
    _, empty = mode._resolved(SimpleNamespace(parking="W", confirmed=confirmed))
    ghost = ("E", "X1")
    seats = {**confirmed, ("E", "T1"): "Red", ghost: "Red", ("E", "T4"): "Green"}
    unknown = [k for k in mode._all_seats() if k not in seats and k not in empty]
    old, _, _ = mode._solve_plan("CCW", seats, "W", unknown, None, None, 1625, None, None, fb=None, tc=2)
    station = RM.RR.station_of(old, 889, 255)
    lock = {k: float(old.d_stations[k]) for k in (station, (station + 1) % len(old.d_stations))}

    seats["N", "T3"] = "Red"
    unknown.remove(("N", "T3"))
    args = ("CCW", seats, "W", unknown, None, lock, 1625, None, None)
    failed, _, _ = mode._solve_plan(*args, fb=None, tc=2)
    original = RM.RR.plan
    locks = []

    def plan(*args, **kwargs):
        locks.append(kwargs["lock"])
        return original(*args, **kwargs)

    monkeypatch.setattr(RM.RR, "plan", plan)
    fixed, kept, unseen = mode._solve_plan(*args, fb=None, tc=2, stale={ghost})
    assert not failed.report["feasible"]
    assert fixed.report["feasible"]
    assert kept == {k: v for k, v in seats.items() if k != ghost}
    assert unseen == unknown
    assert locks == [lock, lock]


def test_carga_interrumpida_mantiene_el_tope():
    mode = RM.RouteMode()
    previous = SimpleNamespace(report={"wall_mm": 114})
    mode.route = SimpleNamespace(report={"wall_mm": 114})
    mode.rv = 201
    mode._cap_interrupted_upload(previous, False, 2245, 91)
    assert mode.rv == 201
    mode._cap_interrupted_upload(previous, True, 2245, 91)
    assert mode.rv == 91

    mode.rv = 200
    mode._cap_interrupted_upload(mode.route, False, 2519, 91)
    assert mode.rv == 91
    mode.rv = 130
    mode._cap_interrupted_upload(mode.route, False, 2595, 91)
    assert mode.rv == 130


def test_fantasma_de_fila_exige_rumbo_hacia_pared():
    confirmed = {("S", "T2"): "Red"}
    plan = {**confirmed, ("S", "T4"): "Red"}
    assert RM.RouteMode._row_ghost_outward(plan, confirmed, (-91, -852, 121))
    assert not RM.RouteMode._row_ghost_outward(plan, confirmed, (-328, -670, 100))
    assert not RM.RouteMode._row_ghost_outward(plan, plan, (-91, -852, 121))
