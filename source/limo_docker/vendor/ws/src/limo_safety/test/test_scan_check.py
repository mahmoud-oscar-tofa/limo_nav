import math

from limo_safety.scan_check import ScanCheck, covers_front, valid_returns

A0, INC, N = -1.919862, 0.01466, 263          # the LIMO's driver: -110 .. +110 deg, 263 beams


def scan(value=2.0):
    return [value] * N


def test_valid_returns_and_front_coverage():
    assert valid_returns(scan(), 0.05, 12.0) == N
    assert valid_returns(scan(0.0), 0.05, 12.0) == 0                     # 0.0 = no return on the LIMO
    assert valid_returns(scan(math.inf), 0.05, 12.0) == 0
    assert covers_front(A0, INC, N)
    assert not covers_front(0.2, INC, N)                                 # does not see straight ahead


def test_nothing_ahead_within_range_is_not_blind():
    """A hall or long corridor: no return in front (beyond 12 m), the side walls still answer."""
    ranges = [0.0 if abs(A0 + i * INC) < 1.0 else 3.0 for i in range(N)]
    c = ScanCheck()
    for k in range(3):
        ok = c.scan(10.0 + 0.1 * k, 10.0 + 0.1 * k, A0, INC, ranges, 0.05, 12.0)
    assert ok, c.reason


def test_blind_or_stale_scan_locks_and_good_scans_rearm():
    c = ScanCheck()
    t = 100.0
    for k in range(3):
        ok = c.scan(t + 0.1 * k, t + 0.1 * k, A0, INC, scan(), 0.05, 12.0)
    assert ok and c.reason == 'ok'
    assert not c.scan(t + 0.3, t + 0.3, A0, INC, scan(0.0), 0.05, 12.0)  # all invalid: locked
    assert 'blind' in c.reason
    assert not c.scan(t + 0.4, t + 0.4, A0, INC, scan(), 0.05, 12.0)     # one good scan is not enough
    c.scan(t + 0.5, t + 0.5, A0, INC, scan(), 0.05, 12.0)
    assert c.scan(t + 0.6, t + 0.6, A0, INC, scan(), 0.05, 12.0)         # third good one: re-armed
    assert not c.tick(t + 1.2)                                            # no scan for 0.6 s
    assert not c.scan(t + 2.0, t + 1.0, A0, INC, scan(), 0.05, 12.0)     # 1 s old
    assert not c.scan(t + 2.1, t + 0.55, A0, INC, scan(), 0.05, 12.0)    # stamp went back
