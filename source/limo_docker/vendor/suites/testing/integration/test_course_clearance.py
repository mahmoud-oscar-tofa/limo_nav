"""Numeric scan fixture for signed scanner bearings and the course turn gate."""
import math
import unittest

from course_clearance import ScanClearance, UNAVAILABLE


class ClearanceTests(unittest.TestCase):
    def test_signed_sectors_wrap_unknown_beams_and_latest_veto(self):
        ranges = [2.] * 361
        ranges[0] = .05
        ranges[-1] = .06
        ranges[90] = .20
        ranges[270] = math.inf
        scan = dict(frame_id='laser_link', angle_min=-math.pi, angle_max=math.pi,
                    angle_increment=math.pi/180, range_min=.03, range_max=12., ranges_m=ranges)
        observer = ScanClearance()
        stamp = 10**9
        observer.observe(scan, stamp)
        first = observer.report(stamp)
        self.assertEqual('lidar_stop', first['latest_turn_veto'])
        self.assertEqual(1, first['sectors']['rear']['scans_with_short_return'])
        self.assertEqual([.05,.05], first['sectors']['rear']['per_scan_min_m_span'])
        self.assertEqual(2, first['sectors']['rear']['median_short_beams_per_scan'])
        self.assertEqual({-180: 1}, first['short_return_scans_by_10deg_center'])
        self.assertEqual(-90, first['sectors']['right']['center_deg_ccw'])
        self.assertEqual(1, first['sectors']['right']['scans_at_stop_range'])
        self.assertEqual(0, first['sectors']['left']['scans_at_stop_range'])
        self.assertEqual(UNAVAILABLE, observer.report(stamp+251_000_000)['latest_turn_veto'])
        self.assertEqual(UNAVAILABLE, ScanClearance().report(stamp)['latest_turn_veto'])

        ranges[:] = [2.] * 361
        observer.observe(scan, stamp+10)
        self.assertIsNone(observer.report(stamp+10)['latest_turn_veto'])
        ranges[10:30] = [math.nan]*20
        observer.observe(scan, stamp+20)
        self.assertEqual('turn_sweep_unobserved', observer.report(stamp+20)['latest_turn_veto'])
        observer.observe(dict(scan, frame_id='wrong'), stamp+30)
        self.assertEqual(UNAVAILABLE, observer.report(stamp+30)['latest_turn_veto'])


if __name__ == '__main__':
    unittest.main()
