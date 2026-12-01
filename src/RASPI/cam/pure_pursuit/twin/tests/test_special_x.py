from pure_pursuit import digital_map as dmod


def test_special_drops_same_sign_x_and_blocks_reseat():
    dm = dmod.DigitalMap()
    dm.confirmed[("N", "X1")] = "Red"
    dm.correct_special_color(("N", "T3"), "Red", "Green")
    assert ("N", "X1") not in dm.confirmed
    assert dm.confirmed[("N", "T3")] == "Green"
    assert not dm._seat_ok("N", "X1", "Red", 0.0, 0.0)
def test_two_special_t_columns_keep_both_x_filters():
    dm = dmod.DigitalMap()
    dm.correct_special_color(("E", "T3"), "Green", "Red")
    dm.correct_special_color(("E", "T4"), "Red", "Green")
    assert dm._special == {("E", "Green"), ("E", "Red")}


def test_special_at_real_x_preserves_its_seat():
    dm = dmod.DigitalMap()
    dm.confirmed[("N", "X1")] = "Red"
    dm.correct_special_color(("N", "X1"), "Red", "Green")
    assert dm.confirmed == {("N", "X1"): "Green"}
    assert not dm._special
