"""Search pre-mapped points for a target object (T7).

Visits each search point with Nav2, turns a full circle there and watches /detections meanwhile.
Returns FOUND as soon as the target is confirmed (also while driving), NOT_FOUND after the last
point. A point Nav2 cannot reach is skipped, so one blocked doorway does not end the search.

    nav = BasicNavigator()
    search = TargetSearch(nav, load_points('search_points_test_area.yaml'))
    result, index = search.run('bottle')                 # FOUND / NOT_FOUND / CANCELLED
    result, index = search.run('bottle', start=index)    # continue from the same point
"""
import math

import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from vision_msgs.msg import Detection2DArray

from target_search.confirm import TargetConfirmer, frame_has

FOUND, NOT_FOUND, CANCELLED = 'FOUND', 'NOT_FOUND', 'CANCELLED'


def load_points(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data.get('frame', 'map'), [tuple(float(v) for v in p) for p in data['points']]


class TargetSearch:
    def __init__(self, navigator, points, detections_topic='/detections', window=10, needed=5,
                 min_confidence=0.5, spin_angle=2 * math.pi, spin_time=40.0, point_time=120.0):
        """navigator: nav2_simple_commander BasicNavigator (also used to receive detections).
        points: (frame, [(x, y), ...]) from load_points."""
        self.nav = navigator
        self.frame, self.points = points
        self.confirmer = TargetConfirmer(window, needed, min_confidence)
        self.min_confidence = min_confidence
        self.spin_angle, self.spin_time, self.point_time = spin_angle, spin_time, point_time
        self.target = None
        self.cancel_requested = False
        navigator.create_subscription(Detection2DArray, detections_topic, self._on_detections, 10)

    def _on_detections(self, msg):
        if self.target is not None:
            self.confirmer.add(frame_has(msg, self.target, self.min_confidence))

    def cancel(self):
        self.cancel_requested = True

    def _pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def _wait(self):
        """Wait for the current Nav2 task; stop it early when the target is confirmed or on cancel."""
        while not self.nav.isTaskComplete():
            if self.confirmer.confirmed:
                self.nav.cancelTask()
                return FOUND
            if self.cancel_requested:
                self.nav.cancelTask()
                return CANCELLED
        return FOUND if self.confirmer.confirmed else self.nav.getResult()

    def run(self, target_class, start=0):
        """Returns (result, index of the point where it ended)."""
        self.target = target_class
        self.confirmer.reset()
        self.cancel_requested = False
        log = self.nav.get_logger()
        for i in range(start, len(self.points)):
            x, y = self.points[i]
            nxt = self.points[i + 1] if i + 1 < len(self.points) else (x + 1.0, y)
            yaw = math.atan2(nxt[1] - y, nxt[0] - x)
            log.info(f'search point {i + 1}/{len(self.points)}: ({x:.2f}, {y:.2f})')
            self.nav.goToPose(self._pose(x, y, yaw))
            result = self._wait()
            if result in (FOUND, CANCELLED):
                return result, i
            if result != TaskResult.SUCCEEDED:
                log.warn(f'search point {i + 1} not reached ({result}), turning here instead')
            self.nav.spin(spin_dist=self.spin_angle, time_allowance=int(self.spin_time))
            result = self._wait()
            if result in (FOUND, CANCELLED):
                return result, i
        return NOT_FOUND, len(self.points) - 1
