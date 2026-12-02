"""ROUTE_PROV1_AHEAD_MM: en la vuelta 1 un solo voto cercano adelante ya es provisional (orillas680)."""
from pure_pursuit import config as C
from pure_pursuit import route_mode as RM

POSE = (128.0, -721.0, 265.0)   # orillas680 11.76 s: recta S en CW, W/T2 roja con 1 voto a ~1 m


def test_prov1(monkeypatch):
    monkeypatch.setattr(C, "ROUTE_PROV1_HOLD_FRAMES", 0, raising=False)
    mode = RM.RouteMode()
    red1 = {"Red": 1, "Green": 0}
    monkeypatch.setattr(C, "ROUTE_PROV1_AHEAD_MM", None, raising=False)
    assert not mode._prov1_ok(("W", "T2"), red1, POSE, "CW")
    monkeypatch.setattr(C, "ROUTE_PROV1_AHEAD_MM", 1200.0, raising=False)
    assert mode._prov1_ok(("W", "T2"), red1, POSE, "CW")
    assert not mode._prov1_ok(("W", "T2"), {"Red": 1, "Green": 1}, POSE, "CW")   # votos mezclados
    assert not mode._prov1_ok(("N", "T2"), red1, POSE, "CW")                     # dos rectas adelante
    assert not mode._prov1_ok(("W", "T2"), red1, (128.0, -721.0, 85.0), "CW")    # atrás del carro
    monkeypatch.setattr(C, "ROUTE_PROV1_AHEAD_MM", 900.0, raising=False)
    assert not mode._prov1_ok(("W", "T2"), red1, POSE, "CW")                     # muy lejos
    monkeypatch.setattr(C, "ROUTE_PROV1_AHEAD_MM", 1200.0, raising=False)
    mode._tc_max = 4
    assert not mode._prov1_ok(("W", "T2"), red1, POSE, "CW")                     # ya no es vuelta 1


def test_prov1_hold(monkeypatch):
    monkeypatch.setattr(C, "ROUTE_PROV1_AHEAD_MM", 1200.0, raising=False)
    monkeypatch.setattr(C, "ROUTE_PROV1_HOLD_FRAMES", 3, raising=False)
    mode = RM.RouteMode()
    red1 = {"Red": 1, "Green": 0}
    got = []
    for _ in range(5):
        mode._step_frame += 1
        got.append(mode._prov1_ok(("W", "T2"), red1, POSE, "CW"))
    assert got == [False, False, False, True, True]
