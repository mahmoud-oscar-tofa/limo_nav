"""Is the LiDAR usable? No ROS, so it can be tested.

Adopted from Mahmoud's scan interlock (code/edge_deploy/scan_interlock.py, testing-integration):
an isolated replay showed Nav2's collision monitor letting 0.10 m/s through when every scan value
was invalid. A scan with no returns has no points, and no points means "nothing in the way" to the
collision monitor; the LIMO's driver even sends 0.0 for "no return". So drive only on a scan that
- is fresh (taken at most max_age s ago and received at most max_age s ago),
- covers the front sector (+-front_half_angle) and
- has at least min_returns valid returns (finite, within range_min .. range_max) in the whole scan.
Not "valid returns ahead": with nothing within the 12 m range in front (a hall, a long corridor)
the front has no returns at all and the robot may drive; a broken or covered LiDAR has none
anywhere.
Unlike the original, the guard re-arms by itself after `rearm` good scans in a row, so a short
LiDAR hiccup does not end a mission; the cause of every lock is logged.
"""
import math

FRONT_HALF_ANGLE = math.radians(30.0)


def covers_front(angle_min, angle_increment, n, half=FRONT_HALF_ANGLE):
    """The scan's beams span +-half around straight ahead."""
    if n < 3 or not angle_increment > 0:
        return False
    last = angle_min + (n - 1) * angle_increment
    return angle_min <= -half + 1e-6 and last >= half - angle_increment


def valid_returns(ranges, range_min, range_max):
    return sum(1 for r in ranges if math.isfinite(r) and range_min <= r <= range_max)


class ScanCheck:
    def __init__(self, max_age=0.5, min_returns=5, rearm=3):
        self.max_age, self.min_returns, self.rearm = max_age, min_returns, rearm
        self.ok = False
        self.reason = 'no scan yet'
        self.good = 0               # good scans in a row
        self.last = None            # receive time of the last good scan
        self.last_stamp = None

    def scan(self, now, stamp, angle_min, angle_increment, ranges, range_min, range_max):
        """A new scan at time now (receive) with header stamp; returns ok."""
        why = None
        if stamp is None or now - stamp > self.max_age or stamp > now + 0.05:
            why = f'scan stamp {now - stamp:.2f} s old' if stamp is not None else 'scan without a stamp'
        elif self.last_stamp is not None and stamp <= self.last_stamp:
            why = 'scan stamp went back (replayed or a restarted driver)'
        else:
            good = valid_returns(ranges, range_min, range_max)
            if not covers_front(angle_min, angle_increment, len(ranges)):
                why = 'the scan does not cover the front'
            elif good < self.min_returns:
                why = f'LiDAR blind: {good} valid returns in the whole scan'
        if why:
            return self._bad(why)
        self.last_stamp, self.last = stamp, now
        self.good += 1
        if not self.ok and self.good >= self.rearm:
            self.ok, self.reason = True, 'ok'
        return self.ok

    def tick(self, now):
        """Call periodically: a scan that stops coming locks too."""
        if self.last is not None and now - self.last > self.max_age:
            self._bad(f'no scan for {now - self.last:.2f} s')
        return self.ok

    def _bad(self, why):
        self.good = 0
        self.ok = False
        self.reason = why
        return False
