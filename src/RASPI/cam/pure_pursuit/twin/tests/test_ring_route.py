"""Modo ruta: planificador (ring_route), localizador y reglas de asientos (route_mode)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from pure_pursuit import config as C
from pure_pursuit import ring_route as RR
from pure_pursuit.localizer import Localizer, build_segments, raycast
from pure_pursuit.route_mode import RouteMode
from pure_pursuit.wro_field import SEATS, randomize, section_to_world


def test_kappa_de_pursuit_ignora_el_pico_corto():
    from pure_pursuit.route_mode import _pursuit_kappa
    n = 100
    x = np.arange(n, dtype=float) * 10.0
    y = np.zeros(n)
    y[50] = 40.0

    class R:
        pass

    r = R()
    r.x, r.y, r.length_mm = x, y, 1000.0
    r.heading_deg = np.full(n, 90.0)
    assert _pursuit_kappa(r, np.array([50]), 200.0)[0] < 0.003
    r.y = np.zeros(n)
    assert _pursuit_kappa(r, np.array([50]), 200.0)[0] < 1e-9


def test_margen_blando_solo_con_mapa_completo():
    from pure_pursuit.route_mode import _prm_for
    assert _prm_for([]).soft_clear_mm == 100.0
    assert _prm_for([("N", "T1")]).soft_clear_mm == 140.0


@pytest.mark.parametrize("seed", [1, 2, 9, 14, 3170839])
def test_plan_valida(seed):
    """Ruta factible, con holgura de la huella, radio y lado de paso correctos."""
    f = randomize(seed)
    r = RR.plan(f.direction, RR.signs_from_field(f), f.parking_section)
    rep = r.report
    assert rep["feasible"]
    assert rep["sign_mm"] >= 40.0
    assert rep["wall_mm"] >= 80.0
    assert rep["island_mm"] >= 80.0
    assert rep.get("barrier_mm", 1e9) >= 80.0
    assert rep["r_min_mm"] >= 150.0
    # lado de paso: rojo a la derecha del sentido, verde a la izquierda
    for s in f.signs:
        i = int(np.argmin(np.hypot(r.x - s.x, r.y - s.y)))
        h = math.radians(r.heading_deg[i])
        right = (s.x - r.x[i]) * math.cos(h) - (s.y - r.y[i]) * math.sin(h)
        # la señal queda a la IZQUIERDA del carro si se pasa por su derecha
        assert (right < 0) == (s.color == "Red"), (s.section, s.seat, s.color)


def test_hug_en_recta_conserva_holgura_en_recta_anterior(monkeypatch):
    seats = {("W", "X2"): "Green"}
    hug = (640.0, -1692.0, -88.0, 20.0)
    normal = RR.plan("CW", seats, "N", park_w=1108.0)
    amplio = RR.plan("CW", seats, "N", park_w=1108.0, hug=hug)
    monkeypatch.setattr(C, "ROUTE_FINAL_HUG_STRAIGHT_ONLY", True)
    recta = RR.plan("CW", seats, "N", park_w=1108.0, hug=hug)

    assert normal.report["feasible"] and amplio.report["feasible"] and recta.report["feasible"]
    assert amplio.report["sign_mm"] < normal.report["sign_mm"] - 50.0
    assert recta.report["sign_mm"] == pytest.approx(normal.report["sign_mm"], abs=2.0)
    assert not np.array_equal(recta.d_stations, normal.d_stations)


def test_plan_desconocidos_y_ancla():
    """Con asientos sin ver la ruta los esquiva; el ancla la hace pasar por el carro."""
    f = randomize(3)
    seats = RR.signs_from_field(f)
    known = dict(list(seats.items())[:2])
    unknown = [(sec, st) for sec in "NESW" for st in SEATS if (sec, st) not in known]
    r = RR.plan(f.direction, known, f.parking_section, unknown=unknown)
    assert r.report["feasible"]
    for sec, st in unknown:
        x, y = section_to_world(sec, *SEATS[st])
        assert np.hypot(r.x - x, r.y - y).min() > 66.0 + 25.0
    anchor = (r.x[100] + 25.0, r.y[100])
    r2 = RR.plan(f.direction, known, f.parking_section, unknown=unknown, anchor=anchor)
    assert np.hypot(r2.x - anchor[0], r2.y - anchor[1]).min() < 45.0


def test_follower_recto():
    """Sobre la ruta y alineado, el pure pursuit casi no gira en recta."""
    f = randomize(1)
    r = RR.plan(f.direction, RR.signs_from_field(f), f.parking_section)
    fol = RR.RouteFollower(r, 200.0)
    n = len(r.x)
    win = np.array([np.abs(r.kappa[(np.arange(30) + i) % n]).max() for i in range(n)])
    k = int(np.argmin(win))                     # 300 mm seguidos casi rectos
    assert win[k] < 1e-3
    wheel = fol.steer(r.x[k], r.y[k], r.heading_deg[k])
    assert abs(wheel) < 3.0


def test_raycast_pared():
    segs = build_segments({}, None)
    d, kind, cosi = raycast(np.array([[0.0, 1000.0]]), np.array([[0.0, 1.0]]), segs)
    assert d[0] == pytest.approx(500.0)
    assert kind[0] == 0 and cosi[0] == pytest.approx(1.0)


def test_localizer_corrige_lateral(monkeypatch):
    """Odometría corrida 40 mm de lado: el ultrasónico lateral la corrige."""
    monkeypatch.setattr(C, "US_DESDE_TOF", False)   # con True dL/dR son los ToF y no cuentan
    loc = Localizer({}, None, 0.0, 1040.0, 90.0)       # cree estar en y=1040; real y=1000
    ack0 = "ACK:V2,yaw=0.00,px=0,py=0"
    loc.update(ack0)
    for i in range(1, 30):
        # avanza hacia +x; dL = pared norte (y=1500) desde y=1000: 500 - 63.5 = 436.5 mm
        loc.update(f"ACK:V2,dL=43.6,yaw=0.00,px={i * 10},py=0")
    assert abs(loc.x[1] - 1000.0) < 15.0


class _DM:
    def __init__(self, conf, parking="S"):
        self.confirmed = conf
        self.parking = parking


def test_reglas_de_asientos():
    rm = RouteMode()
    conf, empty = rm._resolved(_DM({("N", "X1"): "Red"}))
    # X va sola: el resto de N vacío; asientos prohibidos del cajón vacíos
    assert all(("N", s) in empty for s in SEATS if s != "X1")
    assert ("S", "T3") in empty and ("S", "T4") in empty and ("S", "X2") in empty
    conf, empty = rm._resolved(_DM({("E", "T4"): "Green"}))
    # misma columna (T2) vacía, la otra columna sigue sin resolver
    assert ("E", "T2") in empty and ("E", "X1") in empty
    assert ("E", "T1") not in empty and ("E", "T3") not in empty


def test_holgura_extra_de_senales_solo_blanda():
    """orillas938-941: +40 blando contra señales aleja la ruta sin volverla infactible (en duro +60 sí lo era)."""
    seats = {("W", "X1"): "Green", ("S", "T3"): "Red", ("S", "T2"): "Green", ("E", "T1"): "Green",
             ("E", "T2"): "Green", ("N", "T3"): "Green", ("N", "T4"): "Red"}
    base = RR.plan("CCW", seats, "W", prm=RR.RouteParams(soft_clear_mm=100.0, w_clear=2.0))
    mas = RR.plan("CCW", seats, "W", prm=RR.RouteParams(soft_clear_mm=100.0, w_clear=2.0, sign_extra_mm=40.0))
    assert base.report["feasible"] and mas.report["feasible"]
    assert mas.report["sign_mm"] >= base.report["sign_mm"] + 15.0
    from pure_pursuit.route_mode import _prm_for
    assert _prm_for([]).sign_extra_mm == C.ROUTE_FULL_SIGN_EXTRA_MM
    assert _prm_for([("N", "T1")]).sign_extra_mm == 0.0


def test_rumbo_del_mapa_se_adelanta_con_la_tasa_de_giro(monkeypatch):
    from pure_pursuit import route_mode as RM
    rm = RouteMode.__new__(RouteMode)
    reloj = iter([10.0, 10.0, 10.1, 10.12, 10.6])
    monkeypatch.setattr(RM.time, "monotonic", lambda: next(reloj))
    monkeypatch.setattr(C, "ROUTE_MAP_HEADING_LEAD_S", 0.11)
    assert rm._map_heading_lead(90.0) == 0.0           # primera pose: sin tasa
    assert rm._map_heading_lead(90.0) == 0.0           # misma pose (entre ACKs)
    assert rm._map_heading_lead(80.0) == pytest.approx(-100.0 * 0.11)   # -10° en 0.1 s
    assert rm._map_heading_lead(80.0) == pytest.approx(-100.0 * 0.11)   # entre ACKs conserva la tasa
    assert rm._map_heading_lead(80.0) == 0.0           # >0.3 s sin cambio: tasa vieja, se olvida
    monkeypatch.setattr(C, "ROUTE_MAP_HEADING_LEAD_S", 0.0)
    assert rm._map_heading_lead(10.0) == 0.0


def test_vuelta1_se_aleja_de_la_isla_en_rectas():
    """Con asientos sin ver (vuelta 1) la ruta no va pegada a la isla: en la recta ya vista se va al centro."""
    from pure_pursuit.wro_field import world_to_section
    unk = [(s, t) for s in "NE" for t in SEATS]          # S ya vista vacía, W = cajón

    def isla(r, secs):
        ds = [1000 - h for x, y in zip(r.x, r.y) for sec in secs
              for h, w in [world_to_section(sec, x, y)] if 0 < h < 1000 and 1000 < w < 2000]
        return float(np.median(ds))

    base = RR.plan("CCW", {}, "W", prm=RR.RouteParams(), unknown=unk)
    lejos = RR.plan("CCW", {}, "W", prm=RR.RouteParams(l1_island_mm=350.0), unknown=unk)
    assert isla(lejos, "S") >= isla(base, "S") + 120
    assert isla(lejos, "NE") >= isla(base, "NE")
    # mapa completo (sin asientos sin ver): no cambia
    full = RR.plan("CCW", {}, "W", prm=RR.RouteParams(l1_island_mm=350.0), unknown=[])
    assert isla(full, "NES") == pytest.approx(isla(RR.plan("CCW", {}, "W", prm=RR.RouteParams(), unknown=[]), "NES"))


def test_cam_sees_fov_and_island():
    from pure_pursuit.route_mode import _cam_sees
    t = math.tan(math.radians(41.5))
    assert _cam_sees(700, 0, 0, -1, 500, -900, t, 1300)            # recta E hacia el sur: S/T2 adelante
    assert not _cam_sees(700, 0, 0, -1, 0, -900, t, 1300)          # la isla tapa el segmento
    assert not _cam_sees(1200, -261, 0, -1, 500, -900, t, 1300)    # 47° de lado: fuera del campo


def test_view_far_off_is_identical_and_on_changes_route():
    unk = [("S", s) for s in SEATS] + [("W", s) for s in SEATS]
    seats = {("E", "T1"): "Green", ("E", "T2"): "Red"}
    a = RR.plan("CW", seats, "W", prm=RR.RouteParams(), unknown=unk)
    b = RR.plan("CW", seats, "W", prm=RR.RouteParams(w_view_far=0.0, w_dodge=0.0, rival_corner=0), unknown=unk)
    assert np.array_equal(a.x, b.x) and np.array_equal(a.y, b.y)
    c = RR.plan("CW", seats, "W", prm=RR.RouteParams(w_view_far=60.0), unknown=unk)
    assert c.report["feasible"] and not np.array_equal(a.x, c.x)
