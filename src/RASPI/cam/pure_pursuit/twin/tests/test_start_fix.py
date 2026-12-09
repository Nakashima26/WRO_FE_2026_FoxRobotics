"""Arranque ciego: cajón movido a lo largo de la recta (wro_field.park_w_of,
start_fix.StartFix)."""

import numpy as np
import pytest

from pure_pursuit import config as C
from pure_pursuit import wro_field as W
from pure_pursuit.digital_map import DigitalMap
from pure_pursuit.route_mode import RouteMode
from pure_pursuit.start_fix import StartFix, guess_w0


def test_world_to_section_roundtrip():
    rng = np.random.default_rng(0)
    for sec in W.SECTIONS_CW:
        for _ in range(5):
            h, w = rng.uniform(0, 1000), rng.uniform(0, 3000)
            h2, w2 = W.world_to_section(sec, *W.section_to_world(sec, h, w))
            assert abs(h - h2) < 1e-9 and abs(w - w2) < 1e-9
        x0, y0 = W.section_to_world(sec, 300, 1000)
        x1, y1 = W.section_to_world(sec, 300, 1001)
        assert np.allclose((x1 - x0, y1 - y0), W.w_axis(sec))


def test_park_pos_keeps_signs_and_moves_stall():
    a = W.randomize(77, start="cajon")
    b = W.randomize(77, start="cajon", park_pos="random")
    assert [(s.section, s.seat, s.color) for s in a.signs] == [(s.section, s.seat, s.color) for s in b.signs]
    assert a.parking_w == W.PARK_W_MIN
    assert W.PARK_W_MIN <= b.parking_w <= W.PARK_W_MAX
    assert b.parking_w == W.randomize(77, start="cajon", park_pos="random").parking_w
    # El carro se mueve con el cajón, a lo largo de +w de la recta.
    d = b.parking_w - a.parking_w
    ax, ay = W.w_axis(a.parking_section)
    assert np.allclose((b.start_x - a.start_x, b.start_y - a.start_y), (d * ax, d * ay), atol=1e-6)
    c = W.randomize(77, start="cajon", park_pos=1400)
    assert c.parking_w == 1400.0


def _drive(sf, sec, direction, true_delta, h_lane=350.0, est="S", seed=0):
    """Carro en el carril a h_lane avanzando por la recta; lecturas del modelo en el δ verdadero."""
    rng = np.random.default_rng(seed)
    hd = W._heading(sec, direction)
    j = int(np.argmin(np.abs(sf.deltas - true_delta)))
    sgn = 1.0 if direction == "CW" else -1.0
    w0 = sf.w0_guess + (150.0 if direction == "CW" else 0.0)
    for k in range(120):
        w = w0 + sgn * 8.0 * k                       # marco supuesto
        x, y = W.section_to_world(sec, h_lane, w)
        vals = {}
        for key, m in (("dF", "us_front"), ("dL", "us_left"), ("dR", "us_right")):
            e = sf._expected_us((x, y, hd), C.SENSOR_MOUNTS[m])[j]
            vals[key] = 200 if not np.isfinite(e) else int(round((e + rng.normal(0, 5)) / 10))
        ack = f"px={8.0 * k:.1f},py=0,yaw=0,dF={vals['dF']},dL={vals['dL']},dR={vals['dR']},est={est}"
        sf.update(ack, (x, y, hd))
        got = sf.converged()
        if got is not None:
            return got, k
    return None, None


def test_converges_cw_and_ccw(monkeypatch):
    # Lecturas de ultrasónico (sin tope): el tope del ToF v2 (f818e9b) deja E/CW δ=0 sin evidencia.
    monkeypatch.setattr(C, "ROUTE_FIX_TOF_MAX_MM", None, raising=False)
    for sec, direction, true in (("N", "CW", 400.0), ("S", "CCW", -300.0), ("E", "CW", 0.0), ("W", "CCW", -690.0)):
        sf = StartFix(sec, direction)
        assert sf.w0_guess == guess_w0(direction)
        got, _k = _drive(sf, sec, direction, true)
        assert got is not None, (sec, direction)
        assert abs(got - true) <= 20.0, (sec, direction, got, true)


def test_ignores_readings_outside_s_c_r():
    sf = StartFix("N", "CW")
    got, _k = _drive(sf, "N", "CW", 400.0, est="I")
    assert got is None and sf.n_frames == 0


@pytest.mark.parametrize("dt,yaw_step,accepted", [
    (1 / 60, 2.24, False),
    (1 / 40, 3.32, False),
    (1 / 60, 1.50, True),
    (1 / 40, 2.25, True),
    (1 / 40, 2.50, True),
    (0.0, 0.50, False),
])
def test_yaw_rate_filter(monkeypatch, dt, yaw_step, accepted):
    monkeypatch.setattr(C, "ROUTE_FIX_MAX_YAW_RATE_DPS", 100)
    sf = StartFix("S", "CCW")
    pose = (0.0, 0.0, 0.0)
    sf.update("px=0,py=0,yaw=359,est=S", pose, 10.0)
    sf.update(f"px=1,py=0,yaw={(359 + yaw_step) % 360},est=S", pose, 10.0 + dt)
    assert sf.n_frames == int(accepted)


def test_box_hits_matches_raycast():
    from pure_pursuit.localizer import raycast
    from pure_pursuit.start_fix import _box_hits
    sf = StartFix("N", "CW")
    rng = np.random.default_rng(1)
    o = rng.uniform(-1490, 1490, (4000, 2))
    o = o[~((np.abs(o[:, 0]) < 510) & (np.abs(o[:, 1]) < 510))]
    a = rng.uniform(0, 2 * np.pi, len(o))
    for d in (np.stack([np.sin(a), np.cos(a)], 1),
              np.array([[1, 0], [0, 1], [-1, 0], [0, -1]] * len(o), float)[:len(o)]):
        d1, k1, c1 = raycast(o, d, sf._static)
        d2, k2, c2 = _box_hits(o, d)
        assert np.allclose(d1, d2) and (k1 == k2).all() and np.allclose(c1, c2)


@pytest.mark.parametrize("votes", [(), (-300.0, -360.0, -301.0)])
def test_incoherent_or_missing_tape_keeps_tof_fallback(monkeypatch, votes):
    monkeypatch.setattr(C, "ROUTE_FOLLOW", True)
    monkeypatch.setattr(C, "ROUTE_START_BLIND", True)
    monkeypatch.setattr(C, "ROUTE_FIX_LINE", True)
    monkeypatch.setattr(C, "ROUTE_FIX_LINE_DECIDE_N", 5)
    monkeypatch.setattr(RouteMode, "_past_straight", lambda *args: False)
    tof_delta = None
    monkeypatch.setattr(StartFix, "converged", lambda self: tof_delta)

    def drive(enabled):
        nonlocal tof_delta
        monkeypatch.setattr(C, "ROUTE_FIX_EARLY_GEOMETRIC_LINE", enabled)
        dm = DigitalMap()
        dm.set_direction("CCW")
        mode = RouteMode()
        mode._line_d.extend(votes)
        mode._line_vote_src.extend(["linea"] * len(votes))

        tof_delta = None
        ack = "ACK:V2,est=S,tc=0,px=100,py=0,yaw=0,dF=95"
        dm.update(ack, [])
        mode.step(dm, "S", ack, True)
        assert not mode.fixed

        tof_delta = -300.0
        ack = "ACK:V2,est=S,tc=0,px=108,py=0,yaw=0,dF=94"
        dm.update(ack, [])
        mode.step(dm, "S", ack, True)
        assert mode.fixed
        assert mode.shift == tof_delta
        return mode.park_w, mode.loc.pose()

    assert drive(True) == drive(False)


@pytest.mark.parametrize("gap,votes,peak,mass,n_inform,expected", [
    (None, ["recta"], -202, 0.90, 34, False),
    (120, ["recta"], -202, 0.90, 34, True),
    (120, ["recta", "recta"], -162, 0.80, 21, True),
    (120, ["recta"], -136, 0.90, 34, False),
    (120, ["recta"], -202, 0.74, 34, False),
    (120, ["recta"], -202, 0.90, 8, True),
    (120, ["recta"], -202, 0.90, 7, False),
    (120, ["recta", "recta"], -416, 0.83, 3, False),
    (120, ["recta", "azul"], -202, 0.90, 34, False),
    (120, ["recta"] * 3, -202, 0.90, 34, False),
])
def test_forced_recta_yields_only_to_disagreeing_firm_tof(
        monkeypatch, gap, votes, peak, mass, n_inform, expected):
    monkeypatch.setattr(C, "ROUTE_FIX_FORCE_RECTA_TOF_GAP_MM", gap)
    mode = RouteMode()
    mode.fix = StartFix("S", "CCW")
    mode.fix.n_inform = n_inform
    mode._line_vote_src.extend(votes)
    assert mode._force_recta_prefers_tof(-16, peak, mass) is expected
