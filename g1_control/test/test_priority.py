from g1_control.utils.priority import ArmReservation


def test_tracking_has_priority():
    guard = ArmReservation()
    assert not guard.acquire('wave', tracking=True)
    assert guard.can_track()


def test_exclusive_reservation():
    guard = ArmReservation()
    assert guard.acquire('wave', tracking=False)
    assert not guard.can_track()
    assert guard.acquire('wave', tracking=False)
    assert not guard.acquire('other', tracking=False)
    assert not guard.release('other')
    assert guard.release('wave')
    assert guard.can_track()
