"""Escritura y lectura del cuadro de cámara limpio (cam.bin): margen ±MARGIN, índice y t."""
import numpy as np

from pure_pursuit.cam_recorder import CamRecorder, read_cam_bin


def test_cam_bin_round_trip_with_margin(tmp_path):
    path = tmp_path / "orillas1_cam.bin"
    rec = CamRecorder(str(path), quality=95, margin=2)
    # 10 cuadros; el color aparece solo en el 5 y el 6 (los 2 previos y los 2 posteriores entran).
    frames = {i: np.full((48, 64, 3), 20 * i, dtype=np.uint8) for i in range(1, 11)}
    for i in range(1, 11):
        rec.step(i, frames[i], has_color=i in (5, 6), t=1000.0 + i)
    rec.stop()
    got = list(read_cam_bin(str(path)))
    assert [g[0] for g in got] == [3, 4, 5, 6, 7, 8]
    assert [g[1] for g in got] == [1003.0, 1004.0, 1005.0, 1006.0, 1007.0, 1008.0]
    assert all(g[2].shape == (48, 64, 3) for g in got)
    # JPEG: el valor medio sobrevive aproximadamente
    assert abs(float(got[0][2].mean()) - 60.0) < 6.0


def test_cam_bin_off_writes_nothing_without_color(tmp_path):
    path = tmp_path / "orillas2_cam.bin"
    rec = CamRecorder(str(path), margin=3)
    for i in range(1, 6):
        rec.step(i, np.zeros((8, 8, 3), np.uint8), has_color=False, t=float(i))
    rec.stop()
    assert list(read_cam_bin(str(path))) == []
