"""Localizer: LOC_TF_WALL_MAX_MM acepta tF lejano a la pared de frente solo con 3 lecturas seguidas (orillas673)."""

from __future__ import annotations

import math

import numpy as np

from pure_pursuit import config as C
from pure_pursuit.localizer import Localizer


def _run(monkeypatch, flag, tfs, tc=11):
    monkeypatch.setattr(C, "LOC_TOF_MAX_MM", {"tL": 400.0, "tR": 400.0, "tF": 240.0, "tB": 240.0})
    monkeypatch.setattr(C, "LOC_TF_WALL_MAX_MM", flag)
    # Pose Pi en (1000, -1000) mirando +x (pared exterior E de frente); el carro real va 170 mm más al este.
    loc = Localizer({}, None, 1000.0, -1000.0, 90.0)
    zh = loc._expect(np.array([1000.0, -1000.0, math.radians(90.0)]), C.SENSOR_MOUNTS["tof_front"], "tof")[0]
    for i, d in enumerate(tfs):
        loc.update(f"ACK:V2,tF={zh - 170 + d:.0f},tc={tc},px={i * 0.01:.2f},py=0,yaw=0")
    return loc


def test_tf_pared_corrige_con_flag(monkeypatch):
    seq = [0, 8, -6, 4]
    assert abs(_run(monkeypatch, None, seq).x[0] - 1000.0) < 1.0          # apagado: tope 240 la tira
    on = _run(monkeypatch, 600.0, seq)
    assert on.n_tf_wall >= 1 and 1100.0 < on.x[0] < 1200.0                 # corrige hacia la pared


def test_tf_pared_no_dispara_sin_condiciones(monkeypatch):
    assert _run(monkeypatch, 600.0, [0, 8]).n_tf_wall == 0                  # solo 2 lecturas
    assert _run(monkeypatch, 600.0, [0, 80, -10, 90]).n_tf_wall == 0        # dispersión > 40 mm
    assert _run(monkeypatch, 600.0, [0, 8, -6, 4], tc=1).n_tf_wall == 0     # fuera de tc 3..11


def test_tf_pared_ignora_obstaculo_de_frente(monkeypatch):
    # Eco constante ~400 mm antes de la pared (señal sin mapear): |nu| grande y estable no debe mover la pose.
    assert _run(monkeypatch, 600.0, [-230, -232, -228, -231]).n_tf_wall == 0
