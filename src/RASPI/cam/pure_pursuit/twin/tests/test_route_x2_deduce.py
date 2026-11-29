"""Carta única X2 deducida (route_mode._resolved, ROUTE_CARD_X2_DEDUCE)."""

from __future__ import annotations

from types import SimpleNamespace

from pure_pursuit import config
from pure_pursuit.route_mode import RouteMode
from pure_pursuit.wro_field import SEATS, SECTIONS_CW


def _run(monkeypatch, conf, unresolved_empty, flag):
    monkeypatch.setattr(config, "ROUTE_CARD_X2_DEDUCE", flag)
    rm = RouteMode.__new__(RouteMode)
    rm.empty = set(unresolved_empty)
    rm.view_count = {}
    rm._x2_ded_logged = False
    return rm._resolved(SimpleNamespace(confirmed=conf, parking="N"))


def _resolved_three(conf_extra=None):
    """N, E, W resueltas (cajón en N: T3/T4/X2 vacíos); S sin tocar.

    El cajón no puede ser la recta de X2 (PARKING_FORBIDDEN_SEATS), así que va en N."""
    conf = {("N", "T1"): "Red", ("E", "T2"): "Green", ("W", "T1"): "Red"}
    empty = {(sec, s) for sec in ("N", "E", "W") for s in SEATS if (sec, s) not in conf}
    if conf_extra:
        conf.update(conf_extra)
    return conf, empty


def test_deduce_la_cuarta_recta_solo_x2(monkeypatch):
    conf, empty = _resolved_three()
    _, out = _run(monkeypatch, conf, empty, True)
    assert {("S", s) for s in SEATS if s != "X2"} <= out
    assert ("S", "X2") not in out


def test_con_x2_confirmado_no_deduce(monkeypatch):
    conf, empty = _resolved_three({("E", "X2"): "Green"})
    empty -= {("E", "X2")}
    _, out = _run(monkeypatch, conf, empty, True)
    assert not any(sec == "S" and s != "X2" for (sec, s) in out)


def test_apagado_no_deduce(monkeypatch):
    conf, empty = _resolved_three()
    _, out = _run(monkeypatch, conf, empty, False)
    assert not any(sec == "S" and s != "X2" for (sec, s) in out)


def test_cajon_en_n_dos_rectas_resueltas_deduce_w(monkeypatch):
    """Cajón en N: con E y S resueltas sin X2, W es la única candidata; el estado de N no importa."""
    conf = {("N", "T1"): "Red", ("E", "T2"): "Green", ("S", "T1"): "Red"}
    empty = {(sec, s) for sec in ("E", "S") for s in SEATS if (sec, s) not in conf}
    _, out = _run(monkeypatch, conf, empty, True)
    assert {("W", s) for s in SEATS if s != "X2"} <= out
    assert ("W", "X2") not in out
