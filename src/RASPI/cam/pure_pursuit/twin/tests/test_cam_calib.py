"""Calibración de cámara del dashboard: un tablero sintético en el piso con pose conocida se recupera."""
import math

import cv2
import numpy as np
import pytest

from pure_pursuit import config as C
from pure_pursuit.dashboard import cam_calib as CC

K, _SIG = CC._lens()
pytestmark = pytest.mark.skipif(K is None, reason="sin lens_calib.npz")


def _R(tilt, yaw, roll):
    t, y, r = map(math.radians, (tilt, yaw, roll))
    fwd = np.array([math.sin(y) * math.cos(t), math.cos(y) * math.cos(t), -math.sin(t)])
    right = np.array([math.cos(y), -math.sin(y), 0.0])
    Rc = np.stack([right, np.cross(fwd, right), fwd])
    Rr = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return Rr @ Rc


def _board(Hf, d, lat, cols=9, rows=6, sq=25.0, s=0.5, rot180=False):
    W, Hh = int((cols + 1) * sq / s) + 40, int((rows + 1) * sq / s) + 40
    can = np.full((Hh, W), 255, np.uint8)
    for i in range(rows + 1):
        for j in range(cols + 1):
            if (i + j) % 2 == 0:
                x0, y0 = 20 + int(j * sq / s), 20 + int(i * sq / s)
                can[y0:y0 + int(sq / s), x0:x0 + int(sq / s)] = 0
    if rot180:
        can = can[::-1, ::-1].copy()
    y0 = d + C.FRONT_OVERHANG_MM
    lat0 = lat - (cols - 1) / 2 * sq
    M = np.array([[s, 0, lat0 - (20 + sq / s) * s], [0, s, y0 - (20 + sq / s) * s], [0, 0, 1]])
    return cv2.warpPerspective(cv2.cvtColor(can, cv2.COLOR_GRAY2BGR), Hf @ M, (640, 480), borderValue=(160, 185, 190))


@pytest.mark.parametrize("rot180", [False, True])
def test_pose_recuperada(rot180):
    R = _R(26.6, 2.0, 0.5)
    t = -R @ np.array([-9.0, 26.0, 81.0])
    Hf = K @ np.column_stack([R[:, 0], R[:, 1], t])
    CC.clear()
    assert CC.detect(_board(Hf, 150, 0, rot180=rot180), 9, 6, 25.0, 150, 0)["ok"]
    r = CC.fit(None, None)
    p = r["pose"]
    assert abs(p["height_mm"] - 81.0) < 1.5
    assert abs(p["tilt_deg"] - 26.6) < 0.3
    assert abs(p["yaw_deg"] - 2.0) < 0.5   # detector de calib_bev_tablero: ~0.3° con un solo tablero de 13 cm
    assert abs(p["right_mm"] + 9.0) < 1.5
    assert r["err_mm"][0] < 2.0
    # lejos (1.5 m) con UN tablero de 13 cm de cerca: extrapola ~27 mm (1.8 %); con más capturas baja
    q = Hf @ np.array([300.0, 1500.0, 1.0])
    f = CC._img_to_floor(CC._LAST["H"], (q[:2] / q[2]).reshape(1, 2))[0]
    assert np.hypot(f[0] - 300.0, f[1] - 1500.0) < 40.0
