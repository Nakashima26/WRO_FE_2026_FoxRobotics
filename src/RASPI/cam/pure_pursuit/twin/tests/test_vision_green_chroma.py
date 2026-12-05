import numpy as np
from vision import Vision


def test_green_chroma_drops_dark_wall_touching_block():
    # Pared negra tras la mudanza: BGR ~(35,42,45) con ruido; parte de sus px cae en H>=30 S>=35 V>=40 con croma ~11.
    img = np.full((240, 320, 3), (200, 205, 210), np.uint8)
    img[40:100, :] = (34, 45, 42)              # pared (px que caen en H>=30)
    img[90:130, 150:180] = (70, 134, 83)       # chico verde pegado a la pared
    vis = Vision(open_cam=False)
    vis.min_contour_area = 200
    for lo, _ in vis.color_ranges["Green"]:
        lo[2] = 40
    _, merged = vis.detect_on(img)
    vis.GREEN_CHROMA_MIN = 16
    _, clean = vis.detect_on(img)
    assert all(h > 45 for _, _, _, h in merged["Green"])   # sin croma la caja incluye la pared
    assert clean["Green"] == [(150, 90, 30, 40)]
