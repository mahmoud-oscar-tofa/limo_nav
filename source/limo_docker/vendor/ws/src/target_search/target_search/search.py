"""Search pre-mapped points for a target object (T7).

Visits each search point with Nav2, turns a full circle there (spin_angle; 0: stands still for
look_time s instead, no turning on the spot) and watches /detections meanwhile.
Returns FOUND as soon as the target is confirmed (also while driving), NOT_FOUND after the last
point, TIMEOUT once the deadline has passed. A point Nav2 cannot reach is skipped, so one blocked
doorway does not end the search; so is a point the robot stops getting closer to (stuck, see
progress.py) or that takes longer than point_time.

After the last fixed point (or with none: there may not even be a map yet) it explores on its own
with limo_mapping's Scout: to the edges of the known map, then to floor the camera has not seen,
never the same spot over and over, until the target is found or nothing is left to see. That needs
pose (the robot's map pose); without it the search ends after the fixed points. Without a /map it
falls back to up to max_views spots chosen on the costmap (viewpoints.py, adopted from the
integration track's search).

    nav = BasicNavigator()
    search = TargetSearch(nav, load_points('search_points_test_area.yaml'))
    result, index = search.run('bottle')                 # FOUND / NOT_FOUND / CANCELLED
    result, index = search.run('bottle', start=index)    # continue from the same point
    result, index = search.run('bottle', deadline=t)     # give up at node time t (s)
"""
import json
import math
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from vision_msgs.msg import Detection2DArray

from limo_mapping import frontier
from limo_mapping.scout import Scout
from target_search.confirm import TargetConfirmer, frame_has
from target_search.progress import Progress
from target_search.viewpoints import Grid, next_view

FOUND, NOT_FOUND, CANCELLED, TIMEOUT, STUCK = 'FOUND', 'NOT_FOUND', 'CANCELLED', 'TIMEOUT', 'STUCK'


def load_points(path):
    """(frame, [(x, y), ...]); path 'none': no fixed points, it explores from the start."""
    if path == 'none':
        return 'map', []
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data.get('frame', 'map'), [tuple(float(v) for v in p) for p in data['points']]


class TargetSearch:
    def __init__(self, navigator, points, detections_topic='/detections', window=10, needed=5,
                 min_confidence=0.5, spin_angle=2 * math.pi, spin_time=40.0, point_time=120.0,
                 in_range=None, pose=None, max_views=6, look_time=4.0):
        """navigator: nav2_simple_commander BasicNavigator (also used to receive detections).
        points: (frame, [(x, y), ...]) from load_points. in_range: () -> bool, whether the target
        can be localized now (e.g. a recent /mission/target_pose). Without it a target seen far
        beyond the depth range would stop the search where it can never be localized.
        spin_angle 0: no turning on the spot at a point; the robot stands still for look_time s
        facing the way it came in (the detector runs about once a second) and finds other
        angles by driving to more views."""
        self.nav = navigator
        self.frame, self.points = points
        self.confirmer = TargetConfirmer(window, needed, min_confidence)
        self.min_confidence = min_confidence
        self.spin_angle, self.spin_time, self.point_time = spin_angle, spin_time, point_time
        self.look_time = look_time
        self.target = None
        self.cancel_requested = False
        self.deadline = None
        self.in_range = in_range or (lambda: True)
        self.pose = pose            # () -> (x, y, yaw) in the map, or None
        self.max_views = max_views if pose is not None else 0
        self.visited = []           # spots looked around from (fixed points and own views)
        self.color = ''
        self.robot_radius = 0.22    # m; grows with the padding (mission_control sets it)
        self.map = self.grid = None
        self.style = {}             # the page's way of exploring (/explore/style)
        self.scout, self.looked_at = Scout(), 0.0
        navigator.create_subscription(String, '/explore/style', self._on_style, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        navigator.create_subscription(OccupancyGrid, '/map', self._on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        navigator.create_subscription(Detection2DArray, detections_topic, self._on_detections, 10)

    def _on_detections(self, msg):
        if self.target is not None:
            self.confirmer.add(frame_has(msg, self.target, self.min_confidence, self.color))

    def _on_style(self, msg):
        self.style = json.loads(msg.data)
        self.scout.apply(self.style)

    def new_scout(self):
        """A Scout for a new search: nothing explored yet, the page's way of exploring."""
        scout = Scout()
        scout.robot_radius = self.robot_radius
        scout.apply(self.style)
        return scout

    def _on_map(self, msg):
        self.map, self.grid = msg, None

    def _grid(self):
        if self.grid is None and self.map is not None:
            i = self.map.info
            self.grid = frontier.Grid(i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height,
                                      self.map.data)
        return self.grid

    def _watch(self):
        """Note which floor the camera sees now, so the search does not go there again."""
        if self.pose is None or self.map is None or time.monotonic() - self.looked_at < 0.25:
            return
        self.looked_at = time.monotonic()
        here = self.pose()
        if here:
            self.scout.look(self._grid(), here)

    def cancel(self):
        self.cancel_requested = True

    def _pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def _now(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def _wait(self, drive=False):
        """Wait for the current Nav2 task; stop it early when the target is confirmed, on cancel,
        at the deadline, or (drive: a goToPose) once the robot is stuck."""
        progress = Progress(self._now(), limit=self.point_time) if drive else None
        while not self.nav.isTaskComplete():
            self._watch()
            if self.found():
                self.nav.cancelTask()
                return FOUND
            if self.cancel_requested:
                self.nav.cancelTask()
                return CANCELLED
            now = self._now()
            if self.deadline is not None and now > self.deadline:
                self.nav.cancelTask()
                return TIMEOUT
            if progress is not None:
                fb = self.nav.getFeedback()
                progress.update(now, getattr(fb, 'distance_remaining', None))
                why = progress.stuck(now)
                if why:
                    self.nav.get_logger().warn(f'search point given up: {why}')
                    self.nav.cancelTask()
                    return STUCK
        return FOUND if self.found() else self.nav.getResult()

    def found(self):
        return self.confirmer.confirmed and self.in_range()

    def run(self, target_class, start=0, deadline=None, color=''):
        """Returns (result, index of the point where it ended). deadline: node time (s) to give up.
        color: only an object of about this colour counts ('': any)."""
        self.color = color
        self.deadline = deadline
        self.target = target_class
        self.confirmer.reset()
        self.cancel_requested = False
        if start == 0:
            self.visited = []       # a new search; a resumed one keeps what it has seen
            self.scout = self.new_scout()
        self.scout.robot_radius = self.robot_radius
        log = self.nav.get_logger()
        for i in range(start, len(self.points)):
            x, y = self.points[i]
            nxt = self.points[i + 1] if i + 1 < len(self.points) else (x + 1.0, y)
            yaw = math.atan2(nxt[1] - y, nxt[0] - x)
            log.info(f'search point {i + 1}/{len(self.points)}: ({x:.2f}, {y:.2f})')
            self.nav.goToPose(self._pose(x, y, yaw))
            result = self._wait(drive=True)
            if result in (FOUND, CANCELLED, TIMEOUT):
                return result, i
            if result != TaskResult.SUCCEEDED:
                log.warn(f'search point {i + 1} not reached ({result}), turning here instead')
            result = self._look_around(x, y)
            if result in (FOUND, CANCELLED, TIMEOUT):
                return result, i
        index = max(start, len(self.points))
        if self.pose is not None and self.map is not None:
            return self._explore(index)
        return self._own_views(index)

    def _explore(self, index):
        """Map and look on until the target is found or nothing is left; index counts the goals."""
        log = self.nav.get_logger()
        nothing = 0
        while True:
            here = self.pose()
            goal = self.scout.next(self._grid(), here, 'fast') if here else None
            if goal is None:            # the map lags behind the last scans: ask three times
                nothing += 1
                if nothing > 3:
                    log.info(f'searched everything reachable ({100 * self.scout.seen_share(self._grid()):.0f} % '
                             f'of the floor seen)')
                    return NOT_FOUND, index
                result = self._look_still(2.0)
            else:
                nothing = 0
                log.info(f'search goal {index + 1}: {goal.kind} at ({goal.cx:.2f}, {goal.cy:.2f}), {goal.path:.1f} m')
                self.nav.goToPose(self._pose(goal.x, goal.y, goal.yaw))
                result = self._wait(drive=True)
                if result == TaskResult.SUCCEEDED:
                    self.scout.reached(goal)
                    self.visited.append((goal.x, goal.y))
                    result = self._look_still(1.5)
                elif result not in (FOUND, CANCELLED, TIMEOUT):
                    self.scout.failed(goal)
                    log.warn(f'search goal {index + 1} not reached ({result}): leaving it out')
                    if result != STUCK:
                        result = self._look_still(0.5)
            if result in (FOUND, CANCELLED, TIMEOUT):
                return result, index
            if goal is not None:
                index += 1

    def _look_around(self, x, y):
        self.visited.append((x, y))
        if not self.spin_angle:
            return self._look_still()
        self.nav.spin(spin_dist=self.spin_angle, time_allowance=int(self.spin_time))
        return self._wait()

    def _look_still(self, seconds=None):
        """Stand still for look_time s, the camera on whatever is ahead."""
        end = self._now() + (self.look_time if seconds is None else seconds)
        while self._now() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            self._watch()
            if self.found():
                return FOUND
            if self.cancel_requested:
                return CANCELLED
            if self.deadline is not None and self._now() > self.deadline:
                return TIMEOUT
        return FOUND if self.found() else NOT_FOUND

    def _own_views(self, index):
        """Search on from spots chosen on the costmap; index counts on after the fixed points."""
        log = self.nav.get_logger()
        while index < len(self.points) + self.max_views:
            robot = self.pose()
            try:
                grid = Grid.from_costmap(self.nav.getGlobalCostmap())
            except Exception as e:  # noqa: BLE001 - no costmap: nothing to choose from
                log.warn(f'no global costmap for the next view ({e})')
                break
            if robot is None:
                break
            if not self.visited:
                self.visited.append(robot[:2])
            view = next_view(grid, robot, self.visited)
            if view is None:
                log.info('no spot nearby shows anything new: searched everything reachable')
                break
            x, y, yaw = view
            log.info(f'own search view {index - len(self.points) + 1}/{self.max_views}: ({x:.2f}, {y:.2f})')
            self.nav.goToPose(self._pose(x, y, yaw))
            result = self._wait(drive=True)
            if result in (FOUND, CANCELLED, TIMEOUT):
                return result, index
            if result != TaskResult.SUCCEEDED:
                log.warn(f'view not reached ({result}), turning here instead')
                here = self.pose()
                x, y = here[:2] if here else (x, y)
            result = self._look_around(x, y)
            if result in (FOUND, CANCELLED, TIMEOUT):
                return result, index
            index += 1
        return NOT_FOUND, index
