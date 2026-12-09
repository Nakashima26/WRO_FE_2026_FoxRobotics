"""a_lat libre de vueltas 2-3 (route_mode._profile_pwm, ROUTE_L23_A_LAT_LIBRE_MM_S2)."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from pure_pursuit import config as C
from pure_pursuit.route_mode import RouteMode

LEN = 4000.0
N = 201
KAPPA = 1.0 / 300.0  # curva de radio 300 mm en toda la ruta


def _mode():  # ruta a y=1500: lejos de la caja de isla (500 mm)
    m = RouteMode.__new__(RouteMode)
    s = np.linspace(0.0, LEN, N)
    r = SimpleNamespace(kappa=np.full(N, KAPPA), s=s, x=s - 200.0, y=np.full(N, 1500.0), length_mm=LEN, direction="CW")
    m.follower = SimpleNamespace(route=r, i=0)
    return m


def _cfg(monkeypatch, libre):
    for name, val in dict(
        ROUTE_PROFILE=True,
        ROUTE_PROFILE_MIN_PWM=None,
        ROUTE_PROFILE_ISLAND_MM=None,
        ROUTE_PROFILE_BRAKE_FF_S=None,
        ROUTE_PROFILE_TIGHT_KAPPA=None,
        ROUTE_L23_K_MM_S_PER_PWM=None,
        ROUTE_L23_MIN_PWM=None,
        ROUTE_L23_A_LAT_MM_S2=1880,
        ROUTE_L23_A_LAT_LIBRE_MM_S2=libre,
        ROUTE_L23_LIBRE_HAZ_MM=350.0,
    ).items():
        monkeypatch.setattr(C, name, val)


def test_libre_apagado_no_cambia(monkeypatch):
    _cfg(monkeypatch, None)
    p_off = _mode()._profile_pwm(None, l23=True)
    _cfg(monkeypatch, 1880)
    assert _mode()._profile_pwm(None, l23=True) == p_off


def test_libre_sin_peligro_sube_velocidad(monkeypatch):
    _cfg(monkeypatch, None)
    p_off = _mode()._profile_pwm(None, l23=True)
    _cfg(monkeypatch, 2700)
    p_on = _mode()._profile_pwm(None, l23=True)
    assert p_on > p_off, (p_off, p_on)


def test_libre_junto_a_senal_no_cambia(monkeypatch):
    signs = np.array([[0.0, 1650.0]])  # a 150 mm de la ruta: zona de peligro
    _cfg(monkeypatch, None)
    p_off = _mode()._profile_pwm(signs, l23=True)
    _cfg(monkeypatch, 2700)
    assert _mode()._profile_pwm(signs, l23=True) == p_off
