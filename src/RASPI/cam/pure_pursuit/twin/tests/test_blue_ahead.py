"""2026-12-01 orillas687: la cinta azul atrás del carro (CW, W) no vota el arranque."""
import types
from pure_pursuit import config as C
from pure_pursuit import route_mode as RM


def _rm(direction):
    r = RM.RouteMode.__new__(RM.RouteMode)
    r.axis = (0.0, 1.0)
    r.votes = []
    r._line_vote_append = lambda d, tag: r.votes.append(d)
    return r, types.SimpleNamespace(direction=direction)


def test_blue_behind_ignored(monkeypatch):
    monkeypatch.setattr(C, "ROUTE_FIX_BLUE_AHEAD_ONLY", True, raising=False)
    for direction, cy, ok in (("CW", -470, False), ("CW", 200, True), ("CCW", -470, True), ("CCW", 200, False)):
        r, dm = _rm(direction)
        r._blue_delta = lambda dm, pose, cy=cy: (1139.0, 150, (-590.0, cy), (-1238.0, -304.0, 98.0))
        r._blue_vote(dm, (-1238.0, -304.0, 98.0))
        assert bool(r.votes) == ok, (direction, cy)
