"""Bandas automáticas del dashboard: el rojo (cruza 0/180) queda fuera del naranja y el rosa vecinos."""
import numpy as np

from pure_pursuit.dashboard import color_fit as CF


def _blob(rng, h, s, v, n=4000, dh=3.0, ds=20.0, dv=25.0):
    px = np.stack([(rng.normal(h, dh, n)) % 180, np.clip(rng.normal(s, ds, n), 0, 255),
                   np.clip(rng.normal(v, dv, n), 0, 255)], 1)
    return px.astype(np.uint8).reshape(1, -1, 3)


def _add(rng):
    CF.reset()
    for lab, (h, s, v) in {"Rojo": (178, 190, 120), "Naranja": (11, 170, 200), "Rosa": (160, 120, 150),
                           "Piso": (20, 30, 200), "Verde": (65, 130, 110), "Azul": (105, 150, 120),
                           "Negro": (100, 30, 25)}.items():
        img = _blob(rng, h, s, v)
        CF.add(img, [{"label": lab, "x": 0, "y": 0, "w": img.shape[1], "h": 1}])


def test_rojo_separado_de_naranja_y_rosa():
    _add(np.random.default_rng(1))
    r = CF.fit_band("Red")
    assert r["ok"] and r["cumple"]
    assert len(r["ranges"]) == 2                      # cruza 0/180
    cov = CF.coverage(r["ranges"])
    assert cov["Rojo"] > 90.0
    assert cov["Naranja"] <= 0.5 and cov["Rosa"] <= 0.5 and cov["Piso"] <= 0.5


def test_todas_las_bandas():
    _add(np.random.default_rng(2))
    out = CF.fit_all({})
    for name in ("Green", "Orange", "Blue", "Pink"):
        assert out[name]["ok"] and out[name]["cumple"], (name, out[name])
        assert out[name]["pos"] > 85.0


def test_sin_muestras():
    CF.reset()
    assert not CF.fit_band("Red")["ok"]
