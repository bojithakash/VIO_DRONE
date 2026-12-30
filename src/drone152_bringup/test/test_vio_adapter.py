from drone152_bringup.vio_adapter_node import convert
from drone_three_interfaces.msg import VioStatus as V


def c(state, age=0.0, lost=None, now=100.0):
    return convert({'state': state} if state is not None else None, age, lost, now)


def test_ok_is_tracking_full_quality():
    s, n, q, u, lost = c('OK')
    assert (s, n, q, u, lost) == (V.TRACKING, 'TRACKING', 1.0, True, None)


def test_degraded_usable_half_quality():
    s, n, q, u, _ = c('DEGRADED')
    assert (s, u) == (V.DEGRADED, True) and q == 0.5


def test_initializing_not_usable():
    s, n, q, u, _ = c('INITIALIZING')
    assert (s, u, q) == (V.UNINITIALIZED, False, 0.0)


def test_lost_and_silence_are_lost():
    assert c('LOST')[0] == V.LOST and not c('LOST')[3]
    s, n, q, u, lost = c('OK', age=0.8)            # no message for 0.8 s: silence is never OK
    assert (s, u, lost) == (V.LOST, False, 100.0)
    assert c(None)[0] == V.LOST


def test_recovering_hold_then_tracking():
    s, n, q, u, lost = c('OK', lost=99.5, now=100.0)       # 0.5 s after the loss ended: still RECOVERING, pose not usable
    assert (s, u) == (V.RECOVERING, False) and lost == 99.5
    s, n, q, u, lost = c('OK', lost=98.0, now=100.0)       # hold elapsed
    assert (s, u, lost) == (V.TRACKING, True, None)
