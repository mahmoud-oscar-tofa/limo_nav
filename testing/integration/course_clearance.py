"""Summarize five seconds of native LiDAR returns in the scanner frame."""
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'testing/replay'))
from replay_gate import Limits, number, sector

LIMITS = Limits(**json.loads((ROOT / 'PROJECT_RECOVERY/config/safety.example.json').read_text()))
SECTOR_NAMES = ('front', 'front_left', 'left', 'rear_left', 'rear', 'rear_right', 'right', 'front_right')
SHORT_RETURN_M = .065
UNAVAILABLE = 'missing, misframed or stale LiDAR'


class ScanClearance:
    def __init__(self):
        self.sectors = {
            name: dict(center_deg_ccw=(45*i+180) % 360-180, scans_observed=0, valid_returns=0,
                       scans_with_short_return=0, scans_at_stop_range=0, per_scan_min_m_span=None)
            for i, name in enumerate(SECTOR_NAMES)
        }
        self.count = 0
        self.first_stamp = None
        self.short_beams = {name: [] for name in SECTOR_NAMES}
        self.short_bin_scans = Counter()
        self.last_stamp = None
        self.last_veto = UNAVAILABLE

    def observe(self, scan, stamp_ns):
        if self.first_stamp is None:
            self.first_stamp = stamp_ns
        self.count += 1
        self.last_stamp = stamp_ns
        _, reason = sector(scan, LIMITS, turning=True)
        self.last_veto = reason
        if scan['frame_id'] != LIMITS.expected_scan_frame:
            self.last_veto = UNAVAILABLE
            return
        if reason == 'invalid_scan':
            return
        minima = {}
        short_beams = Counter()
        short_bins = set()
        for i, distance in enumerate(scan['ranges_m']):
            if not number(distance) or not scan['range_min'] <= distance <= scan['range_max']:
                continue
            angle = math.degrees(scan['angle_min'] + i*scan['angle_increment'])
            name = SECTOR_NAMES[int((angle+22.5) % 360 // 45)]
            minima[name] = min(distance, minima.get(name, math.inf))
            self.sectors[name]['valid_returns'] += 1
            if distance <= SHORT_RETURN_M:
                short_beams[name] += 1
                center = int((angle+5) % 360 // 10) * 10
                short_bins.add((center+180) % 360-180)
        for name in SECTOR_NAMES:
            self.short_beams[name].append(short_beams[name])
        self.short_bin_scans.update(short_bins)
        for name, distance in minima.items():
            row = self.sectors[name]
            row['scans_observed'] += 1
            row['scans_with_short_return'] += int(distance <= SHORT_RETURN_M)
            row['scans_at_stop_range'] += int(distance <= LIMITS.stop_range_m)
            span = row['per_scan_min_m_span'] or [distance, distance]
            row['per_scan_min_m_span'] = [min(distance, span[0]), max(distance, span[1])]

    def report(self, now_ns):
        age = None if self.last_stamp is None else now_ns - self.last_stamp
        reason = self.last_veto if age is not None and 0 <= age <= int(LIMITS.max_age_s*1e9) else UNAVAILABLE
        sectors = {}
        for name, row in self.sectors.items():
            span = row['per_scan_min_m_span']
            counts = self.short_beams[name]
            sectors[name] = dict(row, per_scan_min_m_span=[round(v, 3) for v in span] if span else None,
                                 median_short_beams_per_scan=median(counts) if counts else None)
        return dict(event='scan_clearance', scope='LiDAR turn check only', frame=LIMITS.expected_scan_frame,
                    scans_received=self.count, sector_width_deg=45, first_scan_stamp_ns=self.first_stamp,
                    latest_scan_stamp_ns=self.last_stamp,
                    latest_scan_age_ms=round(age / 1e6, 1) if age is not None else None,
                    latest_turn_veto=reason, stop_range_m=LIMITS.stop_range_m,
                    diagnostic_short_range_m=SHORT_RETURN_M, sectors=sectors,
                    short_return_scans_by_10deg_center=dict(sorted(self.short_bin_scans.items())))


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=[])
    node = rclpy.create_node('limo_readonly_turn_clearance', enable_rosout=False, start_parameter_services=False)
    observer = ScanClearance()

    def receive(msg):
        stamp = msg.header.stamp
        scan = {k: getattr(msg, k) for k in ('angle_min', 'angle_max', 'angle_increment', 'range_min', 'range_max')}
        scan.update(frame_id=msg.header.frame_id, ranges_m=list(msg.ranges))
        observer.observe(scan, stamp.sec*10**9 + stamp.nanosec)

    try:
        node.create_subscription(LaserScan, '/scan', receive, qos_profile_sensor_data)
        end = time.monotonic() + 5
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0., min(.1, end-time.monotonic())))
        summary = observer.report(node.get_clock().now().nanoseconds)
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 2 if summary['latest_turn_veto'] else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
