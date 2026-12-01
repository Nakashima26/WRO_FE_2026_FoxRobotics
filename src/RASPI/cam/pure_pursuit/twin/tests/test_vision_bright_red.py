"""Camera replay of the tall red in the first lap of orillas600."""
from pathlib import Path
from runpy import run_path

import cv2
import numpy as np
import pytest

import vision

from pure_pursuit import config as C
from pure_pursuit.bev import BEVTransformer
from pure_pursuit.digital_map import DigitalMap
from pure_pursuit.surprise import SurpriseInterpreter, estimate_height


@pytest.mark.parametrize("prior_ceiling", [False, True], ids=["candidate", "old-v200"])
def test_orillas600_bright_red_reaches_map_as_green(monkeypatch, prior_ceiling):
    # Load the production Pi 5 thresholds without changing other vision tests.
    monkeypatch.setenv("FOX_PI5_CAMARA", "1")
    detector = run_path(vision.__file__)["Vision"](open_cam=False)
    detector.min_contour_area = C.SURPRISE_MIN_CONTOUR_AREA
    if prior_ceiling:
        detector.color_ranges["Red"][0][1][2] = 200
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14.0)
    monkeypatch.setattr(C, "SURPRISE_MAGENTA_TOP_TRIM", True)
    monkeypatch.setattr(C, "SURPRISE_RED_NOT_MAGENTA", True)

    bev = BEVTransformer()
    detector.small_object_filter = lambda box: (
        (height := estimate_height(bev, box, frame.shape)) is not None
        and abs(height - 50) <= C.SURPRISE_HEIGHT_TOL_MM
    )
    dm = DigitalMap()
    dm.set_direction("CW")
    dm._tc = 1
    surprise = SurpriseInterpreter()
    fixture = Path(__file__).parent / "data" / "orillas600"
    poses = [(134, -393.4, 714.8, 89.62), (135, -393.4, 714.8, 89.62),
             (136, -359.4, 715.0, 92.52)]
    for idx, x, y, heading in poses:
        frame = np.zeros((480, 640, 3), np.uint8)
        crop = cv2.imread(str(fixture / f"{idx}.png"))
        frame[:crop.shape[0], :crop.shape[1]] = crop
        dm.pose_xy, dm._view_heading = (x, y), heading
        _, positions = detector.detect_on(frame)
        out = surprise.interpret(positions, bev, frame.shape, dm, image=frame)
        for obs in surprise.observations:
            if obs["confirmed_mm"] == 150 and obs["position_valid"] and obs["seat"]:
                dm.correct_special_color(obs["seat"], obs["visible"], obs["driving"])
    assert not out["Red"]
    assert bool(out["Green"]) != prior_ceiling
    assert dm.confirmed == ({} if prior_ceiling else {("N", "T3"): "Green"})
