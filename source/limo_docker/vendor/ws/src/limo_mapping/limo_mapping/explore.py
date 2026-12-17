"""Drive around on its own while slam_toolbox maps: to the edges of the known map (frontiers) the
robot can reach, until none is left (mode full) or only the big open parts, quickly (mode fast).
No reachable frontier left: the room is closed all around, and it stops (the camera tags the objects
it saw on the way). views: true also drives to the spots that show the camera floor it has not seen
yet, so that every object in the room gets detected. limo_mapping/scout.py chooses the goals and
remembers what was seen and visited, so the robot does not come back to the same spot again and again.

Carried away while it explores (sessions.py): it stops, waits until the robot knows where it is and
goes on from there.

  ros2 run limo_mapping explore --ros-args -p mode:=full     every place it can get to, then back
  ros2 run limo_mapping explore --ros-args -p mode:=fast     big openings first, no turns at the goals,
                                                             stops after time_limit; then back

Needs mapping.launch.py (slam_toolbox, map -> base_link) and Nav2 (navigate_to_pose, spin). The
LiDAR only sees forward (-110° to +110°). It drives straight on at once while the way is free, then to the
frontiers in arcs. turn_in_place (false) turns on the spot when stuck, and
look_around_every s > 0 adds a full turn now and then (off: on the spot the LIMO's wheels scrub and turning
takes long; sessions' drift checks correct the pose while it drives). Nav2 (Smac Hybrid-A*) plans arcs and
short reverses, only over mapped floor. Goals the robot cannot reach (Nav2 fails, no progress within goal_timeout, or
it got no closer within stuck_time) are left out from then on; when it got stuck it turns half a circle,
or (turn_in_place false) backs up 0.25 m, but only over floor the map shows free.
A pause (/safety/pause, limo_server pause()) cancels the current goal; after it, the next frontier is chosen again.

It does not stop between goals: the next one is sent while it still drives to the last.
A frontier that is still there after the robot stood in front of it (glass, a black surface, beyond
the LiDAR's range) is left out: without this it would drive to the same spot again and again.

Parameters (-1 = the mode's default):
  mode            full | fast
  min_frontier    shortest frontier to go to, m (full 0.3, fast 0.8)
  time_limit      s of exploring before it goes back (full 1800, fast 300)
  speed           m/s while exploring (0.5; the next goal is sent while driving, so it does not stop)
  robot_radius    m: gaps narrower than twice this are not driven through (0.22)
  approach       m: how far from a frontier the robot may stand (0.6)
  goal_timeout    s for one goal (90)
  stuck_time      s without getting stuck_distance closer to the goal: stuck (10)
  stuck_distance  m (0.15)
  views           after the frontiers, also drive to floor the camera has not seen (false: it stops
                  as soon as the room is closed)
  return_home     drive back to where it started (true)
  turn_in_place   turn on the spot when stuck or to look around (false: on this floor the wheels scrub and
                  it hardly turns; it then backs up over mapped floor and drives arcs)
  look_around_every  s between two looks all around while mapping (0: never; the drift checks do it driving)
"""
import json
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from limo_mapping.frontier import Grid
from limo_mapping.ready import nav_active
from limo_mapping.runlog import RunLog
from limo_mapping.runlog import save as save_run
from limo_mapping.scout import Scout
from limo_mapping.sessions_core import part_of
from limo_mapping.trail import Trail

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
DEFAULTS = {'full': {'min_frontier': 0.3, 'time_limit': 1800.0, 'speed': 0.5, 'spin_at_goals': False, 'min_view': 0.6},
            'fast': {'min_frontier': 0.8, 'time_limit': 300.0, 'speed': 0.5, 'spin_at_goals': False, 'min_view': 1.5}}
NORMAL_SPEED = 0.5      # Nav2's speed for everything else (limo_nav2 nav2_params.yaml)


def say(text):
    print(text, flush=True)


class Explorer:
    def __init__(self):
        self.nav = BasicNavigator('explore')
        n = self.nav
        p = lambda name, default: n.declare_parameter(name, default).value   # noqa: E731
        self.mode = p('mode', 'full')
        if self.mode not in DEFAULTS:
            raise SystemExit(f'mode must be full or fast, not {self.mode}')
        d = DEFAULTS[self.mode]
        auto = lambda v, key: d[key] if v < 0 else v                          # noqa: E731
        self.min_frontier = auto(p('min_frontier', -1.0), 'min_frontier')
        self.time_limit = auto(p('time_limit', -1.0), 'time_limit')
        self.speed = auto(p('speed', -1.0), 'speed')
        self.robot_radius = p('robot_radius', 0.22)
        self.approach = p('approach', 0.6)
        self.goal_timeout = p('goal_timeout', 90.0)
        self.stuck_time = p('stuck_time', 10.0)
        self.stuck_distance = p('stuck_distance', 0.15)
        self.return_home = p('return_home', True)
        self.turn_in_place = p('turn_in_place', False)
        self.look_around_every = p('look_around_every', 0.0)
        self.looked_around = time.monotonic()
        self.spin_at_goals = d['spin_at_goals'] and self.turn_in_place

        self.map = None
        self.maps = 0               # maps received: "a new map since then"
        self.paused = False
        self.lost = False           # carried away, and the robot does not know where it is yet
        self.scout = Scout(robot_radius=self.robot_radius, approach=self.approach,
                           min_frontier=self.min_frontier, min_view=d['min_view'], views=p('views', False))
        self.padding, self.min_gap = 0.0, 0.0
        self.looked_at = 0.0
        self.trail = Trail()        # the track it drove: known to fit, it backs along it when a goal fails
        self.recording = True       # not while it backs along it
        self.runlog = None          # RunLog of this mapping run, for the page's Results
        self.scan = None            # the latest /scan, for creep()
        n.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        # the lowest-priority input of twist_mux, Nav2's own: anything else (gamepad, pause, e-stop) wins, and
        # the collision monitor still checks it
        self.cmd_pub = n.create_publisher(Twist, '/nav/nav2_cmd_vel', 10)
        n.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        n.create_subscription(Bool, '/safety/pause', lambda m: setattr(self, 'paused', m.data), LATCHED)
        n.create_subscription(String, '/localization/status', self.on_localization, LATCHED)
        n.create_subscription(Float32, '/nav/padding', self.on_padding, LATCHED)
        n.create_subscription(Float32, '/nav/min_gap', self.on_min_gap, LATCHED)
        n.create_subscription(String, '/explore/style', self.on_style, LATCHED)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        self.param_client = n.create_client(SetParameters, '/controller_server/set_parameters')

    # -------------------------------------------------- helpers

    def on_map(self, msg):
        self.map = msg
        self.maps += 1

    def on_localization(self, msg):
        # lost while driving itself: sessions maps on where it was (explore goes on); carried away or
        # looking itself up on a saved map: wait until it knows where it is
        s = json.loads(msg.data)
        self.lost = s.get('state') == 'searching' or (s.get('state') == 'lost' and s.get('carried', True))

    def on_padding(self, msg):
        """The distance Nav2 keeps (the app's padding): goals closer to a wall cannot be reached."""
        self.padding = msg.data
        self.set_radius()

    def on_style(self, msg):
        """The page's tickboxes: most open way first, biggest openings first, look at unseen floor."""
        self.scout.apply(json.loads(msg.data), views=True)

    def on_min_gap(self, msg):
        """Nav2 plans through no gap narrower than this (limo_nav2 live_map): no goals behind one."""
        self.min_gap = msg.data
        self.set_radius()

    def set_radius(self):
        self.scout.robot_radius = max(self.robot_radius, 0.15 + self.padding, self.min_gap / 2)

    def look(self):
        """Note what the camera sees now, 4 times a second."""
        if self.map is None or self.lost or time.monotonic() - self.looked_at < 0.25:
            return
        self.looked_at = time.monotonic()
        here = self.pose()
        if here:
            if self.recording:
                self.trail.add(here)
            self.scout.look(self.grid(), here)
            if self.runlog is not None:
                self.runlog.sample(here[0], here[1], lambda: self.grid().known_area())

    def new_map(self, wall_s=5.0):
        """Wait (at most wall_s) for a map made after now: the one that shows what the robot just saw."""
        seen = self.maps
        return self.wait(lambda: self.maps > seen, wall_s)

    def now(self):
        return self.nav.get_clock().now().nanoseconds * 1e-9

    def spin(self, seconds=0.05):
        rclpy.spin_once(self.nav, timeout_sec=seconds)
        time.sleep(0.01)      # spin_once returns at every /tf message (100+ Hz): no busy loop
        self.look()

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def grid(self):
        m = self.map
        i = m.info
        return Grid(i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height, m.data)

    def wait(self, check, wall_s):
        end = time.monotonic() + wall_s
        while time.monotonic() < end:
            self.spin()
            if check():
                return True
        return False

    def set_speed(self, speed):
        if not self.param_client.wait_for_service(timeout_sec=2.0):
            say('controller_server parameters not available: driving at Nav2\'s speed')
            return
        value = Parameter(name='FollowPath.desired_linear_vel')
        value.value.type = ParameterType.PARAMETER_DOUBLE
        value.value.double_value = float(speed)
        future = self.param_client.call_async(SetParameters.Request(parameters=[value]))
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=2.0)

    def cancel(self):
        """Cancel the running Nav2 task, at most 5 s (BasicNavigator.cancelTask has no limit)."""
        if self.nav.goal_handle is not None and not self.nav.isTaskComplete():
            rclpy.spin_until_future_complete(self.nav, self.nav.goal_handle.cancel_goal_async(), timeout_sec=5.0)

    def wait_unpaused(self):
        if not (self.paused or self.lost):
            return False
        self.cancel()
        say('moved by hand: waiting until the robot knows where it is' if self.lost else
            'paused: goal cancelled, waiting')
        while self.paused or self.lost:
            self.spin(0.1)
        say('resumed')
        return True

    def goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.nav.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def run_task(self, timeout, done_early=None, target=None, stop_early=True):
        """Wait for the running Nav2 task: 'ok', 'failed', 'timeout', 'paused', 'early' (done_early()
        said the goal is not needed any more) or 'stuck' (target given: no closer to it by
        stuck_distance within stuck_time; Nav2 alone can keep turning back and forth for minutes).
        stop_early False: 'early' leaves the robot driving, the caller sends the next goal right away."""
        end, check_at = self.now() + timeout, 0.0
        wall_end = time.monotonic() + timeout * 3 + 30
        best, best_at, stuck_check = math.inf, self.now(), 0.0
        while not self.nav.isTaskComplete():
            self.look()
            if self.wait_unpaused():
                return 'paused'
            if self.now() > end or time.monotonic() > wall_end:
                self.cancel()
                return 'timeout'
            if done_early and time.monotonic() > check_at:
                check_at = time.monotonic() + 0.5
                if done_early():
                    if stop_early:
                        self.cancel()
                    return 'early'
            here = None
            if target and time.monotonic() > stuck_check:
                stuck_check = time.monotonic() + 0.5
                here = self.pose()
            if here:
                d = math.hypot(target[0] - here[0], target[1] - here[1])
                if d < best - self.stuck_distance:
                    best, best_at = d, self.now()
                elif self.now() - best_at > self.stuck_time:
                    self.cancel()
                    return 'stuck'
        return 'ok' if self.nav.getResult() == TaskResult.SUCCEEDED else 'failed'

    def back_along(self, attempt):
        """Back along its own track to the attempt-th latest junction (or attempt m back): floor it has
        driven over, so it fits, and from there Nav2 plans another way. False: no track to back along, or it
        could not."""
        i = self.trail.back_to(attempt)
        if i is None:
            return False
        route, length = self.trail.route(i), self.trail.along[-1] - self.trail.along[i]
        junction = i in self.trail.junctions()
        say(f'   backing {length:.1f} m along its own track to {"a junction" if junction else "where it was"}, '
            'to try another way from there')
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.nav.get_clock().now().to_msg()
        path.poses = [self.goal(*p) for p in route]     # facing as it drove there: it backs up
        self.recording = False
        try:
            self.nav.followPath(path)
            outcome = self.run_task(30 + 20 * length, target=route[-1][:2])
        finally:
            self.recording = True
        if outcome in ('ok', 'early'):
            self.trail.cut(i)
            return True
        say(f'   could not back along its track ({outcome})')
        return False

    def unstick(self):
        """Back up 0.25 m along the track it came (no turn_in_place), so Nav2 has room for an arc
        to the next goal. turn_in_place: half a turn on the spot, away from what held it; too close
        to a wall to turn (Nav2 refuses: a corner would hit it): back up 0.15 m first."""
        if not self.turn_in_place:
            if not self.free_behind(0.25):
                # no backing up blind, and no turn on the spot (turn_in_place false: the wheels scrub, the
                # odometry counts the turn short and Nav2's spin goes on and on): clear the costmaps and a
                # bit forward where the LiDAR sees floor
                say('   stuck, the floor behind not on the map: clearing the costmaps, creeping ahead if free')
                self.nav.clearAllCostmaps()
                self.wait(lambda: False, 1.0)
                self.creep(lambda: False, 2.0)
                return
            say('   stuck: backing up 0.25 m the way it came')
            self.nav.backup(backup_dist=0.25, backup_speed=0.08, time_allowance=12)
            if self.run_task(20) == 'failed':
                # "Collision Ahead": the costmap has something right behind it, often an old reading or the
                # robot's own track. Clear it: what is really there is back with the next scans
                say('   cannot back up: clearing the costmaps and trying again')
                self.nav.clearAllCostmaps()
                self.wait(lambda: False, 1.0)
                self.nav.backup(backup_dist=0.25, backup_speed=0.08, time_allowance=12)
                self.run_task(20)
            return
        say('   stuck: turning half a circle on the spot')
        self.nav.spin(spin_dist=math.pi, time_allowance=30)
        if self.run_task(40) == 'failed' and self.free_behind(0.15):
            say('   cannot turn here: backing up 0.15 m over mapped floor, then turning')
            self.nav.backup(backup_dist=0.15, backup_speed=0.08, time_allowance=10)
            self.run_task(15)
            self.nav.spin(spin_dist=math.pi, time_allowance=30)
            self.run_task(40)

    def look_around(self):
        """Now and then a full turn on the spot: SLAM and the localization see every wall at once and correct
        the drift that built up while the LiDAR only looked ahead."""
        if not self.turn_in_place or self.look_around_every <= 0 or \
                time.monotonic() - self.looked_around < self.look_around_every:
            return
        say('   turning once on the spot: a look all around to check the map and its place')
        self.cancel()
        self.turn_around()
        self.looked_around = time.monotonic()

    def turn_around(self):
        self.nav.spin(spin_dist=2 * math.pi, time_allowance=60)
        return self.run_task(80)

    def step_ahead(self):
        """0.3 m straight on, into what the LiDAR sees: the robot's own spot is not on the map yet."""
        self.nav.driveOnHeading(dist=0.3, speed=0.1, time_allowance=10)
        return self.run_task(15)

    def free_behind(self, distance, rear=0.17, half_width=0.12):
        """Is the floor from the robot's back to distance m behind it mapped and free? The LiDAR sees only
        ahead, so backing up is blind: only over floor it has seen."""
        here, g = self.pose(), self.grid()
        if here is None:
            return False
        c, s = math.cos(here[2]), math.sin(here[2])
        d = rear
        while d <= rear + distance + 1e-9:
            for side in (-half_width, 0.0, half_width):
                cell = g.cell(here[0] - c * d - s * side, here[1] - s * d + c * side)
                if cell is None or not g.free[cell]:
                    return False
            d += 0.05
        return True

    def front_clear(self, distance=0.7, half_angle=math.radians(25)):
        """Does the LiDAR see nothing closer than distance m within half_angle of straight ahead?"""
        msg = self.scan
        if msg is None:
            return False
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if abs(a) <= half_angle and msg.range_min < r < distance:
                return False
        return True

    def creep(self, until, seconds, speed=0.12):
        """Drive slowly straight ahead while the way is clear, for at most `seconds` or until until():
        the robot moves right away (and maps on the way) instead of standing while Nav2 starts. Stops
        before anything within 0.7 m."""
        end, moved, asked = time.monotonic() + seconds, False, 0.0
        while time.monotonic() < end and not self.paused:
            if time.monotonic() - asked > 0.5:       # until() may ask Nav2: not at every step of 0.1 s
                asked = time.monotonic()
                if until():
                    break
            go = self.front_clear()
            self.cmd_pub.publish(Twist(linear=Vector3(x=speed if go else 0.0)))
            moved = moved or go
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        self.cmd_pub.publish(Twist())
        return moved

    # -------------------------------------------------- exploring

    def near(self, x, y, distance):
        here = self.pose()
        return here is not None and math.hypot(x - here[0], y - here[1]) < distance

    def explored(self, cx, cy, radius=0.3):
        """True once no unknown cell is left within radius of the frontier's middle."""
        g = self.grid()
        here = g.cell(cx, cy)
        if here is None:
            return True
        k = max(1, round(radius / g.res))
        r, c = here
        return not g.open_unknown[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1].any()

    def run(self):
        say(f'explore ({self.mode}): frontiers from {self.min_frontier} m, at {self.speed} m/s, '
            f'at most {self.time_limit:.0f} s' + (', a full turn at every goal' if self.spin_at_goals else ''))
        client, told = self.nav.create_client(GetState, '/bt_navigator/get_state'), False
        ready = lambda: nav_active(self.nav, client) and self.map is not None and self.pose() is not None  # noqa: E731
        # moving at once: forward while the LiDAR shows free floor, mapping on the way, while Nav2 gets ready
        if self.creep(ready, 4.0):
            say('drove ahead while Nav2 got ready')
        while not nav_active(self.nav, client):
            if not told:
                say('waiting until Nav2 is active')
                told = True
            time.sleep(0.3)
        if not self.wait(lambda: self.map is not None and self.pose() is not None, 60.0):
            raise SystemExit('no /map or no map -> base_link after 60 s: is mapping running?')
        start, t0, wall0 = self.pose(), self.now(), time.monotonic()
        self.runlog = RunLog('mapping', self.mode, clock=self.now)
        area0 = self.grid().known_area()
        self.set_speed(self.speed)
        # straight on as long as the way is free, no turn on the spot first: it maps while it drives
        if not self.creep(lambda: False, 3.0):
            say('nothing free straight ahead: going for the first goal')

        goals = reached = failures = 0
        empty_since, complete = None, False
        rechecked = None        # known m² when it last retried what failed, before believing it is done
        rechecks = 0
        try:
            while self.now() - t0 < self.time_limit and time.monotonic() - wall0 < self.time_limit * 3:
                self.wait_unpaused()
                self.spin()
                here = self.pose()
                f = self.scout.next(self.grid(), here, self.mode) if here else None
                if f is None:      # the map can lag behind the last scans (1 s): be sure twice
                    if empty_since is None:
                        empty_since = time.monotonic()
                    elif time.monotonic() - empty_since > 1.5 and rechecks < 2 and (
                            rechecked is None or self.grid().known_area() > rechecked + 1.0):
                        # a scan that hit nothing, a costmap full of old marks, goals left out after a slip:
                        # a second chance for those before calling it done (a full turn only if turn_in_place)
                        say('   no open edge left: clearing the costmaps and retrying what failed before stopping')
                        rechecked, empty_since, rechecks = self.grid().known_area(), None, rechecks + 1
                        self.scout.blocked.clear()
                        self.nav.clearAllCostmaps()
                        if self.turn_in_place:
                            self.turn_around()
                            self.looked_around = time.monotonic()
                        else:
                            self.wait(lambda: False, 2.0)
                        continue
                    elif time.monotonic() - empty_since > 1.5:
                        say('the room is closed: no open edge left that it can reach' if not self.scout.views else
                            'no reachable frontier left and nothing the camera has not seen: the map is complete')
                        complete = True
                        break
                    self.wait(lambda: False, 1.0)
                    continue
                empty_since = None
                goals += 1
                self.runlog.event(f'goal {goals}')
                what = f'frontier {f.gain:.1f} m long' if f.kind == 'frontier' else f'{f.gain:.1f} m² for the camera'
                say(f'goal {goals}: {what} at ({f.cx:.2f}, {f.cy:.2f}), {f.path:.1f} m away')
                # a new goal replaces the one it drives to (Nav2 takes it over without stopping)
                self.nav.goToPose(self.goal(f.x, f.y, f.yaw))
                # no need to go all the way: the edge is mapped, the robot is nearly there (the LiDAR sees
                # 6 m: the rest of it will be mapped anyway), or the camera saw most of it in passing.
                # The robot drives on meanwhile: the next goal comes before it stops.
                early = (lambda: self.explored(f.cx, f.cy) or self.near(f.x, f.y, 0.5)) if f.kind == 'frontier' \
                    else (lambda: self.scout.left(self.grid(), f) < 0.4 * f.gain)
                outcome = self.run_task(self.goal_timeout, early, target=(f.x, f.y), stop_early=False)
                backed = False
                for attempt in (1, 2):      # back along its own track to a junction, and from there again
                    if outcome not in ('failed', 'timeout', 'stuck') or not self.back_along(attempt):
                        break
                    backed = True
                    say(f'   goal {goals} again, from there')
                    self.nav.goToPose(self.goal(f.x, f.y, f.yaw))
                    outcome = self.run_task(self.goal_timeout, early, target=(f.x, f.y), stop_early=False)
                if outcome in ('failed', 'timeout', 'stuck'):
                    self.scout.failed(f)
                    say(f'   {outcome}: leaving that one out')
                    failures += 1
                    if failures % 3 == 0:     # goal after goal fails: the costmaps hold what is not there
                        say('   several goals in a row failed: clearing the costmaps')
                        self.nav.clearAllCostmaps()
                        self.wait(lambda: False, 1.0)
                    if outcome in ('stuck', 'failed') and not backed:
                        self.unstick()
                    continue
                failures = 0
                if outcome == 'ok':
                    reached += 1
                    self.scout.reached(f)
                    if self.spin_at_goals:
                        self.turn_around()
                        self.looked_around = time.monotonic()
                self.look_around()
                say(f'   {"revealed on the way" if outcome == "early" else outcome}; '
                    f'{self.grid().known_area():.1f} m² known, '
                    f'{100 * self.scout.seen_share(self.grid()):.0f} % of the floor seen by the camera')
            else:
                say(f'time limit ({self.time_limit:.0f} s) reached')
        finally:
            self.cancel()
            self.set_speed(NORMAL_SPEED)

        back = None
        here = self.pose()
        apart = here is not None and part_of(here[0]) != part_of(start[0])
        if apart:
            say('this part is not joined to the map it started on: not driving back')
        if self.return_home and not apart:
            say(f'back to the start ({start[0]:.2f}, {start[1]:.2f})')
            tries = 0
            outcome = 'paused'
            while outcome == 'paused' or (outcome in ('stuck', 'failed') and tries < 3):
                if outcome in ('stuck', 'failed'):
                    tries += 1
                    self.unstick()
                self.nav.goToPose(self.goal(*start))
                outcome = self.run_task(240, target=start)
            back = outcome == 'ok'
            say('   back at the start' if back else f'   NOT back at the start ({outcome})')
        area = self.grid().known_area()
        minutes = (self.now() - t0) / 60
        say(f'explored {area:.1f} m² (+{area - area0:.1f}) in {minutes:.1f} min: {goals} goals, {reached} reached, '
            f'{len(self.scout.blocked)} left out')
        print('RESULT ' + json.dumps({'test': 'explore', 'mode': self.mode, 'area_m2': round(area, 1),
                                      'time_s': round(self.now() - t0), 'goals': goals, 'reached': reached,
                                      'left_out': len(self.scout.blocked), 'complete': complete, 'back': back}), flush=True)
        path = save_run(self.runlog.finish('COMPLETE' if complete else 'TIME LIMIT', area_m2=round(area, 1),
                                           added_m2=round(area - area0, 1), goals=goals, reached=reached,
                                           left_out=len(self.scout.blocked), back=back,
                                           camera_seen=round(self.scout.seen_share(self.grid()), 2)))
        if path:
            say(f'run saved: {path}')
        # verdicts for the test client: full must leave nothing reachable unmapped, fast must add map
        if self.mode == 'full':
            say(f'PASS: every reachable area mapped ({area:.1f} m²)' if complete else
                f'FAIL: time limit reached with reachable frontiers left ({area:.1f} m² mapped)')
        else:
            say(f'PASS: fast map of {area:.1f} m² in {minutes:.1f} min' if area > area0 + 1.0 else
                f'FAIL: the map hardly grew (+{area - area0:.1f} m²)')
        if back is False:
            say('FAIL: did not get back to the start')


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # Ctrl+C and stop (SIGINT, SIGTERM) must not shut ROS down before the cleanup in run() (cancel
    # the Nav2 goal, reset the speed): with rclpy's own handler the context was gone first, the goal
    # kept driving and the cleanup crashed ("context is invalid"). Now both are a KeyboardInterrupt.
    # Set here, not left to Python: a process started in the background by a script ignores SIGINT.
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    explorer = Explorer()
    try:
        explorer.run()
    except KeyboardInterrupt:
        explorer.cancel()
        if explorer.runlog is not None and explorer.map is not None:     # stopped by hand: kept as well
            save_run(explorer.runlog.finish('STOPPED', area_m2=round(explorer.grid().known_area(), 1)))
    finally:
        explorer.nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
