import math

import pytest

from pure_pursuit.localizer import Localizer


@pytest.mark.parametrize("dt", [0.025, 1 / 60])
def test_odom_yaw_lag_uses_elapsed_time(dt):
    loc = Localizer({}, None, 0.0, 0.0, 0.0)
    for i in range(11):
        now = i * dt
        advance = loc._odom_yaw_advance(now, (350 + now * 100) % 360, 0.06)
    assert math.degrees(advance) == pytest.approx(6)
    loc._predict(0, 0, 0)
    loc._predict(100, 0, 0, advance)
    assert loc.pose() == pytest.approx((-100 * math.sin(advance), 100 * math.cos(advance), 0))
    assert loc._odom_yaw_advance(1.0, 10, 0.06) == 0.0
