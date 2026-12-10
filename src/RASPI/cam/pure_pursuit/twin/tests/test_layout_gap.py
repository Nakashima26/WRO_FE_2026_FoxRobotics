from pure_pursuit import wro_field as W


def _gap(monkeypatch, v):
    if v: monkeypatch.setenv("TWIN_PARK_GAP_MM", v)
    else: monkeypatch.delenv("TWIN_PARK_GAP_MM", raising=False)
    b = W.layout_field("CCW W 1000 W/T1:G").barriers
    return min(p[1] for p in b[1]) - max(p[1] for p in b[0])


def test_layout_respeta_hueco_del_gemelo(monkeypatch):
    assert abs(_gap(monkeypatch, None) - W.PARK_GAP_MM) < 1e-6
    assert abs(_gap(monkeypatch, "270") - 270.0) < 1e-6
