"""2026-12-01: la madera magenta del cajón no debe salir Red con RED_REJECT_PINK; la lata roja sí.
Colores HSV medidos en cam.bin (orillas640-680), umbrales Red de la Pi 5."""
import cv2
import numpy as np

from vision import Vision


def _frame(h, s, v):
    hsv = np.zeros((480, 640, 3), np.uint8)
    hsv[..., 1:] = (0, 220)                       # piso blanco
    hsv[150:250, 250:350] = (h, s, v)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def _vision_pi5():
    vis = Vision(open_cam=False)
    vis.color_ranges["Red"] = [(np.array([0, 110, 40]), np.array([7, 255, 255])),
                               (np.array([168, 110, 40]), np.array([179, 255, 235]))]
    vis.RED_BR_MAX, vis.RED_GR_MAX = 0.70, 0.60
    return vis


def test_madera_rejected_only_when_enabled_lata_kept():
    vis = _vision_pi5()
    madera = _frame(172, 125, 90)         # H 170-177, S 115-135, B/R ~0.64
    madera_limite = _frame(179, 111, 90)  # H envuelta -1, B/R ~0.58
    lata_br_alto = _frame(1, 111, 180)    # B/R ~0.58, fuera del tramo magenta
    lata = _frame(4, 190, 180)            # H 3-4, S 163-203
    lata_brillante = _frame(177, 155, 190)  # 665/666: H med 177 (-3), S 146-160, B/R ~0.45
    assert vis.detect_on(madera)[1]["Red"]          # apagado: comportamiento anterior
    assert vis.detect_on(madera_limite)[1]["Red"]
    vis.RED_REJECT_PINK = True
    assert not vis.detect_on(madera_limite)[1]["Red"]
    assert vis.detect_on(lata_br_alto)[1]["Red"]
    assert not vis.detect_on(madera)[1]["Red"]
    assert vis.detect_on(lata)[1]["Red"]
    assert vis.detect_on(lata_brillante)[1]["Red"]


def test_dark_brown_wall_rejected_only_when_enabled():
    vis = _vision_pi5()
    vis.RED_REJECT_PINK = True
    wall = _frame(5, 187, 43)
    red = _frame(5, 187, 70)
    assert vis.detect_on(wall)[1]["Red"]
    vis.RED_REJECT_DARK = True
    assert not vis.detect_on(wall)[1]["Red"]
    assert vis.detect_on(red)[1]["Red"]
