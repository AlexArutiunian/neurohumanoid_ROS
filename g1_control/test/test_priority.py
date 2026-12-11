from g1_control.utils.priority import ArmReservation


def test_tracking_has_priority():
    guard = ArmReservation()
    assert not guard.acquire('wave', can_yield=False)
    assert guard.can_move()


def test_exclusive_reservation():
    guard = ArmReservation()
    assert guard.acquire('wave', can_yield=True)
    assert not guard.can_move()
    assert guard.acquire('wave', can_yield=True)
    assert not guard.acquire('other', can_yield=True)
    assert not guard.release('other')
    assert guard.release('wave')
    assert guard.can_move()
