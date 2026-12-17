"""Mission control (T9, T10): the state machine that runs a whole "find the <object>" mission.

"Find the red backpack and come back" (/mission/find, what the app sends; JSON {"class"[, "color",
"vla"]}): works with or without a saved map, the room may be unknown.
  IDLE -> COMMAND -> SEARCH -> LOCALIZE -> TAG -> HOME -> ARRIVED: explore until the first object that
  fits is seen, put it on the map, drive back to where the command was given. One that is on the map
  already is checked first (DRIVE -> CHECK). With "vla": true, or a thing the detector has no class
  for, LightNav-0 does the looking (VLA_SEARCH); silent or at the wrong thing: SEARCH takes over.
  "Go to the red backpack" (/mission/goto with {"class"[, "color"]}) then drives to what was tagged.
  A goto with "vla": true: LightNav-0 drives there (VLA_DRIVE), told the way from where the robot is; Nav2
  (DRIVE) takes over when it does not answer, stops short or comes no closer.
  With "revisit": true the find goes on after HOME: back to what it found (DRIVE -> APPROACH) and parks
  there, its front about park_gap (5 cm) from the object: a slow creep after Nav2's stop, watched by
  the LiDAR, the object's place on the map and the collision monitor's small "park" zone.

"Find the <class>" (/mission/target_class, plain):
  IDLE -> COMMAND -> DRIVE -> CHECK -> APPROACH -> ARRIVED for one seen before (on the object map,
  nearest first): drive next to it and check with the camera that it is still there. Not there (or
  not reachable): the next one seen before. None (left): SEARCH for it, with the detector more
  sensitive to that class (object_detection target_conf, search_conf here), then
  SEARCH -> LOCALIZE -> DRIVE -> APPROACH -> ARRIVED. FAILED when the search does not find it.
  guide_user: true gives the original T9/T10 mission instead: SEARCH -> LOCALIZE -> RETURN -> ALERT
  -> GUIDE -> APPROACH (back to the user, then guide them to the object).

"Go to this object" (/mission/goto, an object picked on the map in the app; JSON {"x", "y"[, "id",
"class", "color", "z", "size"]}): IDLE -> COMMAND -> DRIVE -> APPROACH -> ARRIVED. DRIVE goes with Nav2
to the closest safe pose facing the object (approach.py), trying up to 4 spread-out poses.

"Back to the start" (/mission/home): IDLE -> COMMAND -> HOME -> ARRIVED, to where the robot first knew its
place on this map. /mission/home_pose (JSON {"x", "y", "yaw"} or null, every second) is that place.

"How would you get there?" (/mission/preview, the same JSON with a "key"; only while no mission runs):
the path to the first of those poses Nav2 finds one to, on /mission/path (JSON {"key", "points": [[x, y]],
"length"} or {"key", "error"}). Nothing moves. /mission/objective (JSON {"kind", "target", "color"}) is
what the last command was about.

APPROACH: LightNav-0 drives the last metres (vln/instruction + mpc/enable). If it does not answer
(vln/status says how long that is worth waiting for: vln_wait while it is connected or connecting),
or ends without getting the robot closer, Nav2 drives to the closest safe pose instead: the mission
still ends next to the object.

A new command is taken in IDLE, ARRIVED and FAILED; while a mission runs, cancel it first.

Runs as one loop on a nav2_simple_commander BasicNavigator node. Every wait spins that node, so the
subscriptions (target class, target pose, user distance, VLN response) stay up to date. Each state
is a method that returns the next state.

Never stuck for long: a Nav2 goal the robot stops getting closer to is given up (not 0.25 m closer
in goal_stuck_time s, or longer than goal_time s), and the whole mission ends in FAILED after
mission_timeout s (back to the start). A target already on the object map (object_localization's
/objects, e.g. found while mapping) is guided to straight away, without searching for it.

Pause (/safety/pause, from the test client): twist_mux already holds Nav2 and the VLN; the mission
also stops its Nav2 task and the VLN, waits, and then runs the state it was in again (the search
goes on from the same point).

Carried away (limo_mapping sessions / relocalize): the same, until the robot knows where it is. When
it was mapping a piece apart and that piece is joined to the map (/map/event), the places the mission
remembers move with it.
"""
import json
import math
import os
import shutil
import subprocess
import time
from collections import deque

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from mission_control.approach import approach_poses, front_clearance, front_gap, gap_needed, spread
from limo_mapping.ready import nav_active
from limo_mapping.runlog import RunLog
from limo_mapping.runlog import save as save_run
from limo_mapping.scout import Scout
from limo_mapping.sessions_core import compose, is_far, part_of
from mission_control.logic import (ahead, bearing, cost_at, drive_instruction, handover_pose, keep_up_wait,
                                   known_of_class, mean_position, nearest_of_class, nearest_tagged, vln_silence)
from object_detection.color import of_detection, same
from target_search.progress import Progress
from target_search.search import CANCELLED, FOUND, TIMEOUT, TargetSearch, load_points

INSTRUCTION = 'Go to the {} in front and stop.'
SEARCH_INSTRUCTION = 'Find the {}, go to it and stop.'


class Cancelled(Exception):
    """Raised inside any wait when /mission/cancel arrives."""


class Paused(Exception):
    """Raised inside any wait when /safety/pause turns on during a mission."""


class TooLong(Exception):
    """Raised inside any wait once the mission has run for mission_timeout."""


ACTIVE = ('COMMAND', 'SEARCH', 'VLA_SEARCH', 'VLA_DRIVE', 'LOCALIZE', 'TAG', 'HOME', 'RETURN', 'ALERT', 'GUIDE', 'DRIVE',
          'CHECK', 'APPROACH')
OPEN = ('IDLE', 'ARRIVED', 'FAILED')       # a new command is taken


class MissionControl:
    def __init__(self):
        self.nav = BasicNavigator('mission_control')
        n = self.nav
        defaults = {
            'search_points': self._share('target_search', 'config/search_points_test_area.yaml'),
            'max_views': 6,       # own search spots after the fixed points (target_search/viewpoints.py)
            'sound_dir': self._share('mission_control', 'sounds'),
            'map_frame': 'map', 'base_frame': 'base_link',
            'normal_speed': 0.5, 'guide_speed': 0.35,
            'localize_timeout': 5.0, 'localize_lookback': 3.0, 'localize_attempts': 3, 'localize_map_range': 4.0,
            'alert_wait': 3.0, 'handover_distance': 1.5,
            'keep_up_stop': 1.5, 'keep_up_resume': 1.0, 'realert_period': 10.0, 'user_timeout': 1.0,
            'turn_and_check': False, 'check_every': 3.0,
            'arrive_distance': 0.5, 'camera_offset': 0.17, 'approach_timeout': 30.0,
            'use_vln': True, 'vln_wait': 20.0, 'min_gap': 0.25, 'low_gap': 0.45,
            'vla_search_time': 120.0,         # s LightNav-0 gets to find the object by itself
            'vla_drive_stuck': 20.0,          # s VLA_DRIVE may go without getting 0.15 m closer
            'vla_search_stuck': 12.0,         # s VLA_SEARCH may go without getting 0.15 m closer to the spot it
                                              # explores (then the next one); twice that without moving 0.3 m
                                              # at all: Nav2's explorer takes over
            'vla_retell': 4.0,                # s at least between new directions to the same spot
            'vla_look_time': 8.0,             # s LightNav-0 looks around at each explored spot (no detector class)
            'vla_spot_reached': 0.3,          # m from a picked spot (no object there) that counts as there
            'park_gap': 0.05,     # m left between the front and the object when parking (revisit)
            'park_speed': 0.025,  # m/s of the creep: inside the collision monitor's small "park" zone
            'park_time': 15.0,    # s the creep may take at most
            'tag_range': 0.7,     # m: an object on the map this close to what was found is the same one
            'idle_after': 5.0,
            'guide_user': False,  # find: back to the user and guide them (T9/T10), not drive to the object
            'search_conf': 0.2,  # detection score that counts for the target while finding it
            'search_spin': 0.0,   # rad turned on the spot at each search spot (0: none, stand and look)
            'look_time': 4.0,     # s standing at a search spot when search_spin is 0
            'check_time': 8.0, 'check_needed': 2,   # CHECK: frames with the target within that time
            'check_gap': 0.8,     # m from the object where CHECK looks at it (closer, only its legs show)
            'forget_checked': 600.0,  # s a spot checked in vain is not tried again
            'mission_timeout': 600.0, 'goal_stuck_time': 30.0, 'goal_time': 180.0,
        }
        for name, value in defaults.items():
            n.declare_parameter(name, value)
        self.p = lambda name: n.get_parameter(name).value  # noqa: E731

        self.state = 'STARTING'                # until Nav2 takes goals; IDLE: ready for a command
        self.target_class = None
        self.color = ''                        # of the target; '': any
        self.request = None                    # the next command: {'kind': 'find' or 'goto', ...}
        self.preview = None                    # the goto to show the path of
        self.goto = None                       # the goto of the running mission; None: a find mission
        self.home = False                      # find: tag it and come back, instead of driving next to it
        self.vla = False                       # find: let LightNav-0 do the looking
        self.found = None                      # find: the object on the map it found
        self.echoes = []                       # target classes published here, heard back on the same topic
        self.detectable = None                 # classes the detector knows; None: not heard
        self.padding = 0.0                     # m, /nav/padding: the distance Nav2 keeps from everything
        self.min_gap = 0.0                     # m, /nav/min_gap: it plans through nothing narrower
        self.redirect = None                   # the state to go on with after the pause that is on now
        self.target_xy = None
        self.vln_status = ''                   # IDLE, RUNNING or ERROR, from vln/status
        self.vln_heard = None                  # node time of the last vln/response
        self.cancel = False
        self.start_pose = None                 # of the mission: where the command was given
        self.home_pose = None                  # of the map: where the robot was first
        self.homing = False                    # the mission is only to go to home_pose
        self.target_poses = deque(maxlen=200)  # (receive time, (x, y)) in the map frame
        self.user = (None, 0.0)                # (distance, receive time)
        self.vln_stop = False
        self.search_index = 0
        self.result = None                     # JSON {"target", "result"} of the last mission that ended
        self.deadline = None                   # node time the running mission gives up (FAILED)
        self.objects = []                      # the object map, /objects: {id, class, color, x, y, z, size}
        self.paused = False                    # /safety/pause is on
        self.pause_hit = False                 # ... and it came during a mission state: leave that state
        self.loc_state = None                  # /localization/status state; None: no relocalize node runs
        self.loc_text = ''
        self.candidates = []                   # find: spots seen before still to go and check
        self.rejected = []                     # (node time, (x, y)) checked there in vain
        self.confirmed = False                 # find: the target was seen where the robot goes
        self.guide = False                     # find: lead the person to it (back to them, then guide)
        self.record = None                        # RunLog of the running mission, for the page's Results
        self.waits = 0                         # times the robot waited for the person while leading

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = n.create_publisher(String, '/mission/state', latched)
        self.start_pub = n.create_publisher(PoseStamped, '/mission/start_pose', latched)
        self.result_pub = n.create_publisher(String, '/mission/result', latched)
        self.home_pub = n.create_publisher(String, '/mission/home_pose', latched)
        n.create_subscription(String, '/mission/home', lambda m: self.take({'kind': 'home', 'class': 'start'}), 10)
        self.path_pub = n.create_publisher(String, '/mission/path', latched)
        self.objective_pub = n.create_publisher(String, '/mission/objective', latched)
        self.instr_pub = n.create_publisher(String, 'vln/instruction', 10)
        self.enable_pub = n.create_publisher(Bool, 'mpc/enable', 10)
        self.target_pub = n.create_publisher(String, '/mission/target_class', 10)
        self.color_pub = n.create_publisher(String, '/mission/target_color', 10)
        self.tag_pub = n.create_publisher(String, '/objects/tag', 10)
        self.park_pub = n.create_publisher(Twist, '/nav/recovery_cmd_vel', 10)
        self.lane_free = (math.inf, 0.0)        # (free m in front of the front edge, when) from /scan
        n.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        n.create_subscription(String, '/mission/target_class', self._on_target_class, 10)
        n.create_subscription(String, '/mission/find', self._on_find, 10)
        n.create_subscription(String, '/mission/goto', self._on_goto, 10)
        n.create_subscription(String, '/mission/preview', self._on_preview, 10)
        n.create_subscription(String, '/detections/classes', self._on_classes, latched)
        n.create_subscription(Float32, '/nav/padding', self._on_padding, latched)
        n.create_subscription(Float32, '/nav/min_gap', self._on_min_gap, latched)
        n.create_subscription(String, '/map/event', self._on_map_event, 10)
        n.create_subscription(String, 'vln/status', lambda m: setattr(self, 'vln_status', m.data), latched)
        n.create_subscription(PoseStamped, '/mission/target_pose', self._on_target_pose, 10)
        n.create_subscription(Float32, '/user/distance', self._on_user, 10)
        n.create_subscription(String, 'vln/response', self._on_vln_response, 10)
        n.create_subscription(Empty, '/mission/cancel', self._on_cancel, 10)
        n.create_subscription(String, '/mission/set_home', self._on_set_home, 10)
        n.create_subscription(Bool, '/safety/pause', self._on_pause, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        n.create_subscription(String, '/localization/status', self._on_localization, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        try:
            from vision_msgs.msg import Detection3DArray
            n.create_subscription(Detection3DArray, '/objects', self._on_objects, latched)
        except ImportError:    # no vision_msgs: no object map either
            pass
        n.create_timer(1.0, self._publish_state)
        n.create_timer(0.5, self._record)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        self.param_client = n.create_client(SetParameters, '/controller_server/set_parameters')
        self.search = TargetSearch(n, load_points(self.p('search_points')), in_range=self.target_in_range,
                                   pose=lambda: self.robot_pose(), max_views=int(self.p('max_views')),
                                   min_confidence=self.p('search_conf'), spin_angle=self.p('search_spin'),
                                   look_time=self.p('look_time'))

    # ---------------------------------------------------------------- helpers

    @staticmethod
    def _share(pkg, rel):
        try:
            return os.path.join(get_package_share_directory(pkg), rel)
        except PackageNotFoundError:
            return rel

    def log(self, text):
        self.nav.get_logger().info(text)

    def now(self):
        return self.nav.get_clock().now().nanoseconds * 1e-9

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        if self.result:     # every second too: ARRIVED lasts 5 s, a client that polls can miss it
            self.result_pub.publish(String(data=self.result))
        # while starting up, no word from the localization does not mean that there is none
        if self.home_pose is None and self.localized() and (self.loc_state or self.state != 'STARTING'):
            try:                # not robot_pose(): that spins, and this is a timer
                t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time()).transform
                self.home_pose = (t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w))
            except TransformException:
                pass
        home = dict(zip(('x', 'y', 'yaw'), self.home_pose)) if self.home_pose else None
        self.home_pub.publish(String(data=json.dumps(home)))        # null: not known (any more)

    def _end(self, result, reason=''):
        """Remember how the mission ended (ARRIVED, FOUND: tagged and back at the start, FAILED or
        CANCELLED) on /mission/result."""
        out = {'target': self.target_class, 'result': result}
        if self.color:
            out['color'] = self.color
        if reason:
            out['reason'] = reason
        if self.goto is not None:
            out['object'] = self.goto.get('id')
        elif self.found is not None:
            out.update(object=self.found.get('id'), x=round(self.found['x'], 2), y=round(self.found['y'], 2))
        self.result = json.dumps(out)
        self.result_pub.publish(String(data=self.result))
        if self.record is not None:
            found = {k: out[k] for k in ('x', 'y') if k in out}
            path = save_run(self.record.finish(result, reason, found=found, waits=self.waits))
            if path:
                self.log(f'run saved: {path}')
            self.record = None

    def _record(self):
        """Twice a second while a mission runs: where the robot is (and how far the person is, leading)."""
        if self.record is None:
            return
        try:                    # not robot_pose(): that spins, and this is a timer
            t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time()).transform
        except TransformException:
            return
        self.record.sample(t.translation.x, t.translation.y, self.user_distance() if self.guide else None)

    def _on_target_class(self, msg):
        cls = msg.data.strip()
        if cls in self.echoes:
            self.echoes.remove(cls)
        elif cls:
            self.take({'kind': 'find', 'class': cls, 'home': False})

    def _on_find(self, msg):
        try:
            find = json.loads(msg.data)
            cls = str(find['class']).strip()
        except (ValueError, KeyError, TypeError) as e:
            self.nav.get_logger().warn(f'ignoring find {msg.data!r}: {e!r}')
            return
        if cls:
            self.take({'home': True, **find, 'class': cls, 'kind': 'find'})

    def _on_scan(self, msg):
        self.lane_free = (front_clearance(msg.ranges, msg.angle_min, msg.angle_increment), self.now())

    def _on_goto(self, msg):
        try:
            goto = json.loads(msg.data)
            if 'x' in goto or not goto.get('class'):      # only a class: the nearest one on the map
                goto['x'], goto['y'] = float(goto['x']), float(goto['y'])
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            self.nav.get_logger().warn(f'ignoring goto {msg.data!r}: {e!r}')
            return
        self.take({**goto, 'kind': 'goto'})

    def _on_preview(self, msg):
        try:
            goal = json.loads(msg.data)
            goal['x'], goal['y'] = float(goal['x']), float(goal['y'])
        except (ValueError, KeyError, TypeError) as e:
            self.nav.get_logger().warn(f'ignoring preview {msg.data!r}: {e!r}')
            return
        self.preview = goal         # worked out between missions (state_idle): the planner is needed for it

    def take(self, request):
        if self.state in OPEN:
            self.request = request
        else:
            self.nav.get_logger().warn(f'ignoring {request["kind"]} {request.get("class")}: '
                                       f'mission busy ({self.state})')

    def _on_classes(self, msg):
        self.detectable = set(json.loads(msg.data))

    def _on_padding(self, msg):
        self.padding = msg.data
        self.search.robot_radius = max(0.22, 0.15 + self.padding, self.min_gap / 2)

    def _on_min_gap(self, msg):
        self.min_gap = msg.data
        self.search.robot_radius = max(0.22, 0.15 + self.padding, self.min_gap / 2)

    def _on_map_event(self, msg):
        """The piece of map the robot was on got its place (joined) or was thrown away (dropped)."""
        event = json.loads(msg.data)
        if event['event'] == 'joined':
            t = event['transform']
            move = lambda xy: compose(t, (xy[0], xy[1], 0.0))[:2]     # noqa: E731
            on_it = lambda x: part_of(x) == event['part']             # noqa: E731
            if self.start_pose and on_it(self.start_pose[0]):
                self.start_pose = compose(t, self.start_pose)
            if self.home_pose and on_it(self.home_pose[0]):
                self.home_pose = compose(t, self.home_pose)
            if self.target_xy and on_it(self.target_xy[0]):
                self.target_xy = move(self.target_xy)
            if self.found and on_it(self.found['x']):
                self.found['x'], self.found['y'] = move((self.found['x'], self.found['y']))
            self.candidates = [move(c) if on_it(c[0]) else c for c in self.candidates]
            self.rejected = [(at, move(xy) if on_it(xy[0]) else xy) for at, xy in self.rejected]
            self.target_poses.clear()
            if self.state in ACTIVE:
                self.pause_hit = True         # the goal that is being driven to lies elsewhere now
                self.search.cancel()
        elif event['event'] == 'opened':      # another map: nothing remembered holds on it
            self.start_pose = self.home_pose = self.target_xy = self.found = None
            self.loc_state = 'searching'      # until sessions says otherwise: home_pose waits for it
            self.candidates, self.rejected = [], []
            self.target_poses.clear()
            if self.state in ACTIVE:
                self.cancel = True
                self.search.cancel()
        elif event['event'] == 'dropped':
            on_it = lambda x: part_of(x) == event['part']             # noqa: E731
            if self.start_pose and on_it(self.start_pose[0]):
                self.start_pose = None
            if self.home_pose and on_it(self.home_pose[0]):
                self.home_pose = None
            self.candidates = [c for c in self.candidates if not on_it(c[0])]
            if self.target_xy and on_it(self.target_xy[0]):
                self.target_xy = self.found = None
                if self.goto is None and self.state in ACTIVE and self.state != 'COMMAND':
                    self.redirect = 'SEARCH'

    def _on_target_pose(self, msg):
        if msg.header.frame_id in ('', self.p('map_frame')):
            self.target_poses.append((self.now(), (msg.pose.position.x, msg.pose.position.y)))

    def target_in_range(self):
        """A target pose came in the last 3 s: the target is close enough to be localized."""
        return any(self.now() - t <= 3.0 for t, _ in self.target_poses)

    def _on_objects(self, msg):
        out = []
        for d in msg.detections:
            h = max(d.results, key=lambda r: r.hypothesis.score, default=None)
            c = d.bbox.center.position
            out.append({'id': d.id, 'class': h.hypothesis.class_id if h else d.id, 'color': of_detection(d),
                        'x': c.x, 'y': c.y, 'z': c.z, 'size': d.bbox.size.x})
        self.objects = out

    def known(self, robot):
        """(class, x, y) of the objects on the map in about the target's colour, on the same piece of
        map as robot."""
        return [(o['class'], o['x'], o['y']) for o in self.objects
                if (not self.color or same(o['color'], self.color)) and part_of(o['x']) == part_of(robot[0])]

    def target_name(self):
        return f'{self.color} {self.target_class}'.strip()

    def _on_user(self, msg):
        self.user = (msg.data, self.now())

    def _on_vln_response(self, msg):
        self.vln_heard = self.now()
        try:
            self.vln_stop = bool(json.loads(msg.data).get('stop', False))
        except (ValueError, AttributeError):
            pass

    def _on_cancel(self, _msg):
        if self.state != 'IDLE':
            self.cancel = True
            self.search.cancel()

    def _on_set_home(self, _msg):
        """The start is where the robot is now: forgotten here, the next state tick takes the robot's
        pose (only between missions: a running one may be driving back to the old start)."""
        if self.state not in ACTIVE:
            self.home_pose = None
            self.log('the start is here now')

    def _on_pause(self, msg):
        if msg.data and not self.paused and self.state in ACTIVE:
            self.pause_hit = True
            self.search.cancel()
        self.paused = msg.data

    def _on_localization(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        was_ok = self.localized()
        self.loc_state, self.loc_text = status.get('state'), status.get('text', '')
        if was_ok and not self.localized() and self.state in ACTIVE:
            self.nav.get_logger().warn(f'localization {self.loc_state} ({self.loc_text}): holding until it is sure again')
            self.pause_hit = True             # never drive on a pose that does not fit the map
            self.search.cancel()

    def localized(self):
        """The pose fits the map (or nothing checks it: no relocalize node). separate: on a piece of
        map of its own, where it can drive as well."""
        return self.loc_state in (None, 'localized', 'separate')

    def held(self):
        return self.paused or not self.localized()

    def wait_localized(self, timeout=60.0):
        """At the start of a mission: wait until relocalize has found the robot on the map."""
        if self.localized():
            return True
        self.log(f'waiting for the localization ({self.loc_state}: {self.loc_text})')
        end = time.monotonic() + timeout
        while not self.localized() and time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if self.cancel:
                raise Cancelled()
        return self.localized()

    def spin(self, seconds=0.05):
        """Process callbacks for a moment; raise Cancelled on /mission/cancel, Paused on a pause,
        TooLong past the mission's deadline (so waiting for a user who never comes ends too)."""
        rclpy.spin_once(self.nav, timeout_sec=seconds)
        if self.cancel:
            raise Cancelled()
        if self.pause_hit:
            raise Paused()
        if self.deadline is not None and self.now() > self.deadline:
            raise TooLong()

    def sleep(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(min(0.1, end - time.monotonic()))

    def user_distance(self):
        d, t = self.user
        return None if d is None or self.now() - t > self.p('user_timeout') else d

    def robot_pose(self, wait=2.0):
        """(x, y, yaw) of base_link in the map, or None after wait s (wall clock).

        Not lookup_transform with a timeout: that blocks this single-threaded node, so no /tf
        arrives while it waits for /tf. Ask without waiting, spin a little, ask again."""
        end = time.monotonic() + wait
        while True:
            try:
                t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time())
                break
            except TransformException as e:
                if time.monotonic() > end:
                    self.nav.get_logger().warn(f'no {self.p("map_frame")} -> {self.p("base_frame")}: {e}')
                    return None
                rclpy.spin_once(self.nav, timeout_sec=0.05)
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def pose_msg(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.p('map_frame')
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def play(self, name):
        path = os.path.join(self.p('sound_dir'), name)
        if os.path.isfile(path) and shutil.which('aplay'):
            subprocess.Popen(['aplay', '-q', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.log(f'sound {name}')
        else:
            self.nav.get_logger().warn(f'sound {name} (not played: file or aplay missing)')

    def set_speed(self, speed):
        """Change RPP's desired_linear_vel at runtime (0.5 search/return, 0.35 guiding)."""
        if not self.param_client.wait_for_service(timeout_sec=2.0):
            self.nav.get_logger().error('controller_server parameter service not available')
            return
        value = Parameter()
        value.name = 'FollowPath.desired_linear_vel'
        value.value.type = ParameterType.PARAMETER_DOUBLE
        value.value.double_value = float(speed)
        future = self.param_client.call_async(SetParameters.Request(parameters=[value]))
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=2.0)
        ok = future.done() and future.result().results[0].successful
        self.log(f'speed {speed} m/s' + ('' if ok else ' FAILED'))

    def run_task(self, on_tick=None, drive=False):
        """Wait for the running Nav2 task. on_tick() may return a value to cancel the task early;
        that value is then returned instead of the task result. drive (a goToPose): 'STUCK' once
        the robot stops getting closer. Raises TooLong past the mission's deadline."""
        progress = Progress(self.now(), self.p('goal_stuck_time'), 0.25, self.p('goal_time')) if drive else None
        while not self.nav.isTaskComplete():
            if self.cancel:
                self.nav.cancelTask()
                raise Cancelled()
            if self.paused or self.pause_hit:
                self.nav.cancelTask()
                raise Paused()
            now = self.now()
            if self.deadline is not None and now > self.deadline:
                self.nav.cancelTask()
                raise TooLong()
            if progress is not None:
                progress.update(now, getattr(self.nav.getFeedback(), 'distance_remaining', None))
                why = progress.stuck(now)
                if why:
                    self.nav.get_logger().warn(f'goal given up: {why}')
                    self.nav.cancelTask()
                    return 'STUCK'
            if on_tick is not None:
                early = on_tick()
                if early is not None:
                    self.nav.cancelTask()
                    return early
        return self.nav.getResult()

    def go_to(self, x, y, yaw, tries=2, on_tick=None):
        """goToPose with retries. True once reached; False when blocked (failed `tries` times) or
        on_tick said 'stop'."""
        for attempt in range(tries):
            self.nav.goToPose(self.pose_msg(x, y, yaw))
            result = self.run_task(on_tick, drive=True)
            if result == TaskResult.SUCCEEDED:
                return True
            if result == 'stop':
                return False
            self.nav.get_logger().warn(f'goal ({x:.2f}, {y:.2f}) failed, attempt {attempt + 1}/{tries}: '
                                       'clearing the costmaps (a person who walked by, an old reading)')
            if attempt + 1 < tries:
                # what really is there comes back with the next scans; what is gone stays gone
                self.nav.clearAllCostmaps()
                self.sleep(1.0)
        return False

    # ---------------------------------------------------------------- states

    def run(self):
        self.log('waiting for Nav2 and the map')
        client = self.nav.create_client(GetState, '/bt_navigator/get_state')
        while rclpy.ok() and not (nav_active(self.nav, client) and self.tf.can_transform(
                self.p('map_frame'), self.p('base_frame'), Time())):
            rclpy.spin_once(self.nav, timeout_sec=0.3)
        self.state = 'IDLE'
        self._publish_state()
        self.log('ready')
        while rclpy.ok():
            try:
                nxt = self.step()
            except Cancelled:
                nxt = self.on_cancel()
            if nxt != self.state:
                self.log(f'{self.state} -> {nxt}')
                self.state = nxt
                if self.record is not None:
                    self.record.event(nxt)
                if nxt == 'ARRIVED':
                    self.deadline = None
                    self._end('FOUND' if self.goto is None and self.home else nxt)
                self._publish_state()

    def step(self):
        """Run the current state; returns the next one."""
        try:
            try:
                # e.g. started while paused, or carried away between two states
                if self.state in ACTIVE and (self.paused or (self.state != 'COMMAND' and not self.localized())):
                    raise Paused()
                return getattr(self, 'state_' + self.state.lower())()
            except Paused:
                return self.on_pause()
        except TooLong:
            return self.fail(f'gave up after {self.p("mission_timeout"):.0f} s')

    def state_idle(self):
        self.cancel = False
        self.pause_hit = False
        self.redirect = None
        while self.request is None:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if self.preview is not None and self.request is None:
                self.show_path()
        request, self.request = self.request, None
        self.preview = None
        self.homing = request['kind'] == 'home'
        self.goto = request if request['kind'] in ('goto', 'home') else None
        self.target_class = request.get('class') or 'object'
        self.color = str(request.get('color') or '')
        self.home = bool(request.get('home'))
        self.vla = bool(request.get('vla'))
        # revisit: find it, back to the start, then to it again and park as close as is safe
        self.revisit = request['kind'] == 'find' and bool(request.get('revisit'))
        self.park = self.revisit
        self.home = self.home or self.revisit
        # lead: find it, come back to the person and guide them there ("take me to the chair")
        self.guide = request['kind'] == 'find' and bool(request.get('guide', self.p('guide_user')))
        kind = 'lead' if self.guide else request['kind']
        self.record = RunLog(kind, request.get('class') or '', clock=self.now) if kind != 'home' else None
        self.waits = 0
        self.objective_pub.publish(String(data=json.dumps(
            {'kind': request['kind'], 'target': request.get('class') or '', 'color': self.color})))
        self.found = None
        self.target_xy = None
        return 'COMMAND'

    def tell_detector(self):
        """The detector and object_localization look out for the target (class and colour)."""
        self.color_pub.publish(String(data=self.color))
        if self.target_class != 'object':
            self.echoes.append(self.target_class)
            self.target_pub.publish(String(data=self.target_class))

    def state_command(self):
        self.target_poses.clear()       # poses of an earlier target do not count
        if not self.wait_localized():
            return self.fail(f'not localized: {self.loc_text}', go_home=False)
        pose = None
        for _ in range(10):
            pose = self.robot_pose()
            if pose is not None:
                break
            self.spin(0.2)
        if pose is None:
            return self.fail('no robot pose in the map', go_home=False)
        self.start_pose = pose
        self.start_pub.publish(self.pose_msg(*pose))
        self.search_index = 0
        self.localize_tries = 0
        self.deadline = self.now() + self.p('mission_timeout')
        self.set_speed(self.p('normal_speed'))
        self.log(f'target "{self.target_class}", start pose ({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})')
        self.look_around(pose)
        if self.homing:
            if self.home_pose is None:
                return self.fail('the start is not known', go_home=False)
            self.start_pose, self.target_xy = self.home_pose, self.home_pose[:2]
            return 'HOME'
        if self.goto is not None:
            if 'x' not in self.goto:
                tagged = nearest_tagged([o for o in self.objects if part_of(o['x']) == part_of(pose[0])],
                                        self.target_class, pose[:2],
                                        lambda o: not self.color or same(o['color'], self.color))
                if tagged is None:
                    return self.fail(f'no {self.target_name()} on the map: find it first', go_home=False)
                self.goto.update(tagged)
            self.target_xy = (self.goto['x'], self.goto['y'])
            self.tell_detector()
            self.log(f'go to {self.target_class} at ({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f})')
            return 'VLA_DRIVE' if self.vla and self.p('use_vln') else 'DRIVE'
        self.confirmed = False
        self.tell_detector()
        if self.guide and not self.home:
            known = nearest_of_class(self.known(pose), self.target_class, pose[:2])
            if known is not None:
                self.target_xy = known
                self.log(f'{self.target_class} already on the object map at ({known[0]:.2f}, {known[1]:.2f}): no search')
                return 'RETURN'
            return 'SEARCH'
        now = self.now()
        self.rejected = [(t, xy) for t, xy in self.rejected if now - t < self.p('forget_checked')]
        self.candidates = known_of_class(self.known(pose), self.target_class, pose[:2],
                                         [xy for _, xy in self.rejected])
        if self.candidates:
            self.log(f'{len(self.candidates)} {self.target_class} seen before: checking the nearest first')
        return self.next_known()

    def next_known(self):
        """Go and check the nearest object of the class seen before; none left: search for it."""
        if self.candidates:
            self.target_xy = self.candidates.pop(0)
            self.log(f'{self.target_class} seen before at ({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f}): '
                     'going there to check')
            return 'DRIVE'
        if self.vla or not self.can_detect():
            return 'VLA_SEARCH'
        self.log(f'no {self.target_name()} known: searching for it (detector more sensitive to it)')
        return 'SEARCH'

    def can_detect(self):
        return self.detectable is None or self.target_class in self.detectable

    def after_found(self):
        """The search saw and localized the target: put it on the map and go back, or drive to it (or,
        guide_user, fetch the user)."""
        self.confirmed = True
        if self.home:
            return 'TAG'
        return 'RETURN' if self.guide else 'DRIVE'

    def look_around(self, pose):
        """While mapping, the map only covers what the front-only LiDAR has seen. Right after start
        that is the area ahead of the LiDAR, not the robot's own spot, and Nav2 cannot plan from
        outside its map. Driving 0.3 m straight ahead (seen free by the LiDAR) puts it on the map;
        no turning on the spot: the LIMO's wheels scrub and it barely turns, and the map smears."""
        try:
            costmap = self.nav.getGlobalCostmap()
        except Exception as e:  # noqa: BLE001 - without a costmap, just try the search
            self.nav.get_logger().warn(f'no global costmap ({e})')
            return
        if cost_at(costmap, pose[0], pose[1]) != 255:
            return
        self.log('robot is outside the known map: driving 0.3 m ahead onto it')
        self.nav.driveOnHeading(dist=0.3, speed=0.1, time_allowance=10)
        self.run_task()

    def state_search(self):
        robot = self.robot_pose()
        if robot and is_far(robot[0]):         # the fixed points are on the other piece of map
            self.search_index = max(self.search_index, len(self.search.points))
        result, self.search_index = self.search.run(self.target_class, self.search_index, self.deadline, self.color)
        self.found_at = self.now()
        if result == CANCELLED:
            raise Cancelled() if self.cancel else Paused()
        if result == TIMEOUT:
            raise TooLong()
        if result == FOUND:
            return 'LOCALIZE'
        return self.fail(f'{self.target_name()} not found: looked everywhere it can get to')

    def state_vla_search(self):
        """LightNav-0 searches the unknown. The explorer's Scout picks the next unexplored edge of the map (then
        floor the camera has not seen), and LightNav-0 is told the way there in words: "Go to the spot about
        2.0 m ahead, a little to the left, and stop." Reached, it gets the next one; no closer for
        vla_search_stuck s, that one is left out. The detector watches all along. Without a detector class
        for the target, LightNav-0 looks around itself at every spot (vla_look_time s), and its stop means
        found. Before the map has any edge it is told to find the target straight away, as before."""
        s = self.search
        s.target, s.color = self.target_class, self.color
        s.confirmer.reset()
        s.scout = Scout()                           # a new search: nothing explored yet
        s.scout.robot_radius = s.robot_radius
        detect = self.can_detect()
        search_text = SEARCH_INSTRUCTION.format(self.target_name())
        self.vln_stop, self.vln_heard = False, None
        start = self.now()
        self.log(f'LightNav-0 looks for the {self.target_name()}, exploring the unknown')
        self.enable_pub.publish(Bool(data=True))
        goal, phase, told, why, stopped = None, 'pick', '', '', None
        best, best_at, look_end, picked = math.inf, start, 0.0, 0.0
        moved_at, moved_from = start, None

        told_at = 0.0

        def tell(text, now=False):
            """New words for LightNav-0; while it drives to one spot at most every vla_retell s, or it
            starts over before it has acted on the last ones and jerks about."""
            nonlocal told, told_at
            if text != told and (now or self.now() - told_at > self.p('vla_retell')):
                self.instr_pub.publish(String(data=text))
                self.vln_stop, told, told_at = False, text, self.now()   # a stop counts for the last words only

        try:
            while True:
                if s.found():
                    self.found_at = self.now()
                    return 'LOCALIZE'
                why = self.vln_gone(start)
                if not why and self.now() - start > self.p('vla_search_time'):
                    why = f'did not find it in {self.p("vla_search_time"):.0f} s'
                if why:
                    break
                here = self._pose_now()
                if here is None:
                    self.spin(0.1)
                    continue
                s._watch()                          # the floor the camera saw is not searched again
                if moved_from is None or math.dist(here[:2], moved_from) > 0.3:
                    moved_at, moved_from = self.now(), here[:2]
                elif self.now() - moved_at > 2 * self.p('vla_search_stuck'):
                    why = f'got nowhere in {2 * self.p("vla_search_stuck"):.0f} s'
                    break
                if phase == 'look':                 # no detector class: LightNav-0 looks here itself
                    if self.vln_stop:
                        stopped, why = self.now(), 'stopped'
                        break
                    if self.now() > look_end:
                        phase = 'pick'
                if phase == 'pick' or (phase == 'wander' and self.now() - picked > 2.0):
                    picked = self.now()
                    goal = s.scout.next(s._grid(), here, 'fast')
                    if goal is None:
                        if phase == 'pick':
                            self.log('no unexplored edge on the map yet: LightNav-0 looks straight on')
                        phase = 'wander'
                    else:
                        self.log(f'LightNav-0 explores: {goal.kind} at ({goal.cx:.2f}, {goal.cy:.2f}), '
                                 f'{math.dist(here[:2], (goal.x, goal.y)):.1f} m away')
                        if abs(bearing(here, (goal.x, goal.y))) > math.radians(110):    # behind: the camera
                            self.nav.spin(spin_dist=bearing(here, (goal.x, goal.y)), time_allowance=10)
                            self.run_task()                                              # cannot see it
                        phase, best, best_at = 'drive', math.inf, self.now()
                        tell(drive_instruction(here, (goal.x, goal.y)), now=True)
                if phase == 'wander':
                    tell(search_text, now=True)
                    if self.vln_stop and not detect:
                        stopped, why = self.now(), 'stopped'
                        break
                elif phase == 'drive':
                    d = math.dist(here[:2], (goal.x, goal.y))
                    if d <= self.p('vla_spot_reached') or (self.vln_stop and d < 1.0):
                        s.scout.reached(goal)
                        if detect:
                            phase = 'pick'
                        else:
                            phase, look_end = 'look', self.now() + self.p('vla_look_time')
                            tell(search_text, now=True)
                    elif self.now() - best_at > self.p('vla_search_stuck') or self.vln_stop:
                        s.scout.failed(goal)        # stopped short (in front of something) or no closer
                        self.log(f'LightNav-0 got no closer to ({goal.cx:.2f}, {goal.cy:.2f}): leaving it out')
                        phase = 'pick'
                    else:
                        if d < best - 0.15:
                            best, best_at = d, self.now()
                        tell(drive_instruction(here, (goal.x, goal.y)))
                self.spin(0.1)
        finally:
            s.target = None
            self.stop_vln()
        if self.can_detect():
            self.log(f'LightNav-0 {why}, and the camera does not show a {self.target_name()}: exploring instead')
            return 'SEARCH'
        if stopped is None:
            return self.fail(f'the detector has no class "{self.target_class}", and LightNav-0 {why}')
        robot = self.robot_pose()
        if robot is None:
            return self.fail('no robot pose in the map', go_home=False)
        try:
            costmap = self.nav.getGlobalCostmap()
        except Exception:  # noqa: BLE001 - then about where it stops in front of things
            costmap = None
        self.target_xy = ahead(costmap, robot)
        self.log(f'LightNav-0 stopped at the {self.target_name()}, about '
                 f'({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f})')
        return self.after_found()

    def state_vla_drive(self):
        """LightNav-0 drives to the place picked on the map. It sees only the camera image, so it is told the
        way again whenever that changes: "Go to the chair, about 2.0 m ahead, a little to the left, and stop."
        Beside or behind the robot it is turned to first. Nav2 (DRIVE) takes over when LightNav-0 does not
        answer, stops short, or comes no closer for vla_drive_stuck s."""
        named = self.target_class not in (None, '', 'object')
        robot = self.robot_pose()
        if robot is None:
            return self.fail('no robot pose in the map', go_home=False)
        turn = bearing(robot, self.target_xy)
        if abs(turn) > math.radians(60):            # out of the camera's view
            self.log(f'turning {math.degrees(turn):.0f} deg toward it first')
            self.nav.spin(spin_dist=turn, time_allowance=15)
            self.run_task()
        self.log(f'LightNav-0 drives to {self.target_name() if named else "the spot"}')
        self.vln_stop, self.vln_heard = False, None
        start = best_at = self.now()
        best, told, why = math.inf, '', ''
        self.enable_pub.publish(Bool(data=True))
        try:
            while True:
                robot = self.robot_pose()
                if robot is None:
                    why = 'lost the robot pose'
                    break
                d = math.dist(robot[:2], self.target_xy)
                there = self.close_enough() if named else d <= self.p('vla_spot_reached')
                if there:
                    self.log(f'LightNav-0 brought it there ({d:.2f} m from the place)')
                    return 'ARRIVED'
                text = drive_instruction(robot, self.target_xy, self.target_name() if named else None)
                if text != told:
                    self.instr_pub.publish(String(data=text))
                    told = text
                if d < best - 0.15:
                    best, best_at = d, self.now()
                why = self.vln_gone(start)
                if not why and self.vln_stop:
                    why = f'stopped {d:.1f} m short'
                if not why and self.now() - best_at > self.p('vla_drive_stuck'):
                    why = f'came no closer in {self.p("vla_drive_stuck"):.0f} s'
                if why:
                    break
                self.spin(0.1)
        finally:
            self.stop_vln()
        self.log(f'LightNav-0 {why}: Nav2 takes over')
        return 'DRIVE'

    def _pose_now(self):
        """(x, y, yaw) of the robot on the map now, or None; no waiting."""
        try:
            t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def vln_gone(self, start):
        """Why LightNav-0, told at `start`, is not worth waiting for any longer, or ''."""
        return vln_silence(self.now(), start, self.vln_heard, self.vln_status, self.p('vln_wait'))

    def state_tag(self):
        """What was found on the object map: the one the detector put there, or a tag of its own."""
        self.deadline = self.now() + self.p('mission_timeout')      # the way back gets its own time
        near = lambda: nearest_tagged(self.objects, self.target_class, self.target_xy,   # noqa: E731
                                      within=self.p('tag_range'))
        if self.can_detect():                   # the object map needs a few sightings: give it a moment
            end = time.monotonic() + 2.0
            while near() is None and time.monotonic() < end:
                self.spin(0.1)
        if near() is None:
            self.tag_pub.publish(String(data=json.dumps({
                'class': self.target_class, 'color': self.color, 'x': self.target_xy[0], 'y': self.target_xy[1]})))
            end = time.monotonic() + 2.0
            while near() is None and time.monotonic() < end:
                self.spin(0.1)
        self.found = dict(near() or {'id': None, 'x': self.target_xy[0], 'y': self.target_xy[1]})
        self.log(f'found: {self.found["id"] or self.target_name()} at ({self.found["x"]:.2f}, {self.found["y"]:.2f})')
        self.play('found.wav')
        return 'HOME'

    def state_home(self):
        """Back to where the command was given. Carried away meanwhile and not joined to that map yet:
        explore until it is (the join moves found and start_pose, _on_map_event, and runs this again)."""
        robot = self.robot_pose()
        but = '' if self.homing else 'found it, but '
        if self.start_pose is None or robot is None:
            return self.fail(f'{but}the way back is not known any more', go_home=False)
        if part_of(robot[0]) != part_of(self.start_pose[0]):
            self.log('not on the map it started on: exploring until the two overlap')
            self.search_index = max(self.search_index, len(self.search.points))
            result, self.search_index = self.search.run('', self.search_index, self.deadline)
            if result == CANCELLED:
                raise Cancelled() if self.cancel else Paused()
            if result == TIMEOUT:
                raise TooLong()
            return self.fail(f'{but}this place could not be joined to the map it started on', go_home=False)
        if self.go_to(*self.start_pose, tries=3) or (self.homing and self.drive_close()):
            if self.revisit and self.found is not None:
                return self.back_to_found()
            return 'ARRIVED'                # homing: something stands on the spot, next to it will do
        return self.fail(f'{but}the way back is blocked', go_home=False)

    def back_to_found(self):
        """Revisit: at the start again; now drive to what was found, as a goto of that object."""
        self.revisit = False                    # once: ARRIVED next time ends the mission
        self.goto = {'kind': 'goto', 'class': self.target_class, **self.found}
        self.target_xy = (self.found['x'], self.found['y'])
        self.deadline = self.now() + self.p('mission_timeout')
        self.log(f'back at the start; now to the {self.target_name()} again, to park next to it')
        return 'DRIVE'                          # Nav2: parking needs its exact pose, not the VLA's

    def state_localize(self):
        """Average the target poses heard shortly before and after the target was confirmed."""
        since = self.found_at - self.p('localize_lookback')
        deadline = self.now() + self.p('localize_timeout')
        while self.now() < deadline:
            seen = [p for t, p in self.target_poses if t >= since]
            if len(seen) >= 5 or (seen and self.now() > self.found_at + 1.0):
                self.target_xy = mean_position(seen[-10:])
                self.log(f'{self.target_class} at ({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f}) from {len(seen)} poses')
                return self.after_found()
            self.spin(0.1)
        robot = self.robot_pose()
        known = nearest_of_class(self.known(robot), self.target_class, robot[:2]) if robot else None
        if known and math.dist(known, robot[:2]) <= self.p('localize_map_range'):
            self.target_xy = known      # no steady target pose, but the object map has one close by
            self.log(f'{self.target_class} at ({known[0]:.2f}, {known[1]:.2f}) from the object map')
            return self.after_found()
        self.localize_tries += 1
        if self.localize_tries >= self.p('localize_attempts'):
            return self.fail(f'{self.target_class} seen but not localized')
        self.nav.get_logger().warn('no target pose, searching again from the same point')
        return 'SEARCH'

    def state_return(self):
        if self.go_to(*self.start_pose):
            return 'ALERT'
        return self.fail('blocked on the way back', go_home=False)

    def state_drive(self):
        """Nav2 to the closest safe pose facing the object; a find then checks it is there."""
        if self.target_xy is None:
            return self.fail('the place was on a part of the map that is gone', go_home=False)
        finding = self.goto is None
        checking = finding and not self.confirmed     # stop where the camera sees the whole object
        if self.drive_close(gap=self.p('check_gap') if checking else None):
            return 'CHECK' if finding and not self.confirmed else 'APPROACH'
        if finding and not self.confirmed:
            self.nav.get_logger().warn(f'cannot get next to the {self.target_class} seen before: the next one')
            return self.next_known()
        return self.fail(f'no reachable pose next to the {self.target_class}', go_home=False)

    def state_check(self):
        """Next to an object seen before, facing it: is it still there? The target class (from the
        lower search_conf) in check_needed detection frames within check_time s."""
        if not self.can_detect():               # nothing to check with: tagged by an earlier mission
            self.confirmed = True
            return 'TAG' if self.home else 'APPROACH'
        s = self.search
        s.target, s.color = self.target_class, self.color
        s.confirmer.reset()
        end = self.now() + self.p('check_time')
        try:
            while self.now() < end:
                if sum(s.confirmer.frames) >= self.p('check_needed'):
                    self.confirmed = True
                    self.log(f'{self.target_class} is there')
                    return 'TAG' if self.home else 'APPROACH'
                self.spin(0.1)
        finally:
            s.target = None
        self.log(f'no {self.target_class} at ({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f}) any more')
        self.rejected.append((self.now(), self.target_xy))
        return self.next_known()

    def target_obj(self):
        obj = dict(self.goto or {})
        obj['x'], obj['y'] = self.target_xy
        return obj

    def close_goals(self, obj, robot, gap=None, tried=(), count=1):
        """Up to count safe poses [(gap, x, y, yaw)] next to obj, facing it, on the latest costmap, the
        best first. Where the robot drives to, and what the path on the page leads to."""
        try:
            costmap = self.nav.getGlobalCostmap()
        except Exception as e:  # noqa: BLE001
            self.nav.get_logger().warn(f'no global costmap ({e})')
            return []
        min_gap, low_gap = (self.p('min_gap'), self.p('low_gap')) if gap is None else (gap, max(gap, self.p('low_gap')))
        min_gap = max(min_gap, self.padding + 0.03)      # closer, Nav2's padded footprint does not fit
        return spread(approach_poses(costmap, obj, min_gap, low_gap, max_gap=max(1.2, min_gap + 0.6),
                                     padding=self.padding),
                      robot[:2], tried, count=count)

    def show_path(self):
        goal, self.preview = self.preview, None
        try:
            found = self.path_to(goal)
        except Exception as e:  # noqa: BLE001 - a path to look at must not end mission control
            found = {'error': f'no path: {e}'}
        self.path_pub.publish(String(data=json.dumps({'key': goal.get('key'), **found})))

    def path_to(self, goal):
        """The path drive_close would take to goal, for the page: {'points', 'length'} or {'error'}."""
        if not self.localized():
            return {'error': 'the robot does not know where it is yet'}
        robot = self.robot_pose(wait=0.5)
        if robot is None:
            return {'error': 'the robot is not on the map yet'}
        if part_of(goal['x']) != part_of(robot[0]):
            return {'error': 'that is on a part of the map that is not joined to this one yet'}
        goals = self.close_goals(goal, robot, count=4)
        if not goals:
            return {'error': 'there is no room for the robot next to it'}
        for _, x, y, yaw in goals:
            path = self.nav.getPath(self.pose_msg(*robot), self.pose_msg(x, y, yaw))
            if path is not None and path.poses:
                points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
                length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
                return {'points': [[round(x, 2), round(y, 2)] for x, y in [*points[:-1:3], points[-1]]],
                        'length': round(length, 2)}
            if self.request is not None or self.preview is not None:
                break                       # something newer to do
        return {'error': 'the robot finds no way to it'}

    def drive_close(self, tries=4, gap=None):
        """goToPose to the closest safe poses facing the target, up to `tries` spread-out ones,
        recomputed from the latest costmap after each failure. True once one is reached."""
        failed = []
        obj = self.target_obj()
        while len(failed) < tries:
            goals = self.close_goals(obj, self.robot_pose() or self.start_pose, gap, failed)
            if not goals:
                self.nav.get_logger().warn('no safe pose left next to the object')
                return False
            reached, x, y, yaw = goals[0]
            self.log(f'approach pose ({x:.2f}, {y:.2f}), {reached:.2f} m from the {self.target_class}')
            if self.go_to(x, y, yaw, tries=1):
                return True
            failed.append(goals[0])
        return False

    def state_alert(self):
        self.play('found.wav')
        self.sleep(self.p('alert_wait'))
        return 'GUIDE'

    def state_guide(self):
        robot = self.robot_pose() or self.start_pose
        costmap = None
        try:
            costmap = self.nav.getGlobalCostmap()
        except Exception as e:  # noqa: BLE001 - any failure falls back to the straight point
            self.nav.get_logger().warn(f'no global costmap ({e}), using the straight hand-over point')
        goal = handover_pose(self.target_xy, robot[:2], costmap, (self.p('handover_distance'), 1.2, 1.0))
        if goal is None:
            return self.fail('no free hand-over point near the object')
        self.log(f'hand-over point ({goal[0]:.2f}, {goal[1]:.2f})')
        self.set_speed(self.p('guide_speed'))
        try:
            reached = self.guide_to(goal)
        finally:
            self.set_speed(self.p('normal_speed'))
        return 'APPROACH' if reached else self.fail('blocked while guiding')

    def guide_to(self, goal):
        """Drive to goal at guiding speed while keeping the user close: wait while they fall behind,
        resume when they catch up. A failed goal is retried once."""
        failures = 0
        travelled_since_check = 0.0
        while True:
            self.wait_for_user()
            self.nav.goToPose(self.pose_msg(*goal))
            last = self.robot_pose()

            def tick():
                nonlocal last, travelled_since_check
                if self.p('turn_and_check'):
                    pose = self.robot_pose()
                    if pose and last:
                        travelled_since_check += math.dist(pose[:2], last[:2])
                        last = pose
                    if travelled_since_check >= self.p('check_every'):
                        return 'check'
                elif keep_up_wait(self.user_distance(), False, self.p('keep_up_stop'), self.p('keep_up_resume')):
                    return 'wait'
                return None

            result = self.run_task(tick, drive=True)
            if result == TaskResult.SUCCEEDED:
                return True
            if result == 'wait':
                self.waits += 1
                self.log(f'user too far ({self.user_distance()}), waiting')
                continue
            if result == 'check':
                travelled_since_check = 0.0
                self.turn_and_check()
                continue
            failures += 1
            if failures >= 2:
                return False
            self.sleep(1.0)

    def turn_and_check(self):
        """Real LIMO: the LiDAR cannot see behind, so turn round to let user tracking measure."""
        self.nav.spin(spin_dist=math.pi, time_allowance=15)
        self.run_task()
        self.sleep(1.5)

    def wait_for_user(self):
        """Block while the user is too far behind; play follow.wav now and every realert_period."""
        stop_at, resume_at = self.p('keep_up_stop'), self.p('keep_up_resume')
        if not keep_up_wait(self.user_distance(), False, stop_at, resume_at):
            return
        next_alert = 0.0
        while keep_up_wait(self.user_distance(), True, stop_at, resume_at):
            if self.now() >= next_alert:
                self.play('follow.wav')
                next_alert = self.now() + self.p('realert_period')
            self.spin(0.1)
        self.log(f'user close again ({self.user_distance():.2f} m), resuming')

    def state_approach(self):
        if self.park:                           # revisit: as close as is safe, then the last cm slowly
            if self.close_enough() or self.drive_close():
                self.park_close()
                return 'ARRIVED'
            return self.fail(f'could not get close to the {self.target_class}', go_home=False)
        # LightNav-0 is told "Go to the <class> in front": a spot picked on the map has no class
        named = self.target_class not in (None, '', 'object')
        if not named:
            self.log('a spot on the map, not an object: Nav2 approach')
        if self.p('use_vln') and named and self.vln_approach():
            return 'ARRIVED'
        if self.close_enough():
            self.log('already as close as is safe')
            return 'ARRIVED'
        self.log('Nav2 approach')
        if self.drive_close():
            return 'ARRIVED'
        return self.fail(f'could not get close to the {self.target_class}', go_home=False)

    def vln_approach(self):
        """LightNav-0 drives the last metres. True when it ended next to the object; False when it
        does not answer (any more) or ends farther than it started (Nav2 then takes over)."""
        self.vln_stop = False
        start = self.now()
        self.vln_heard = None
        robot = self.robot_pose()
        gap0 = front_gap(robot, self.target_obj()) if robot and self.target_xy else None
        self.instr_pub.publish(String(data=INSTRUCTION.format(self.target_name())))
        self.enable_pub.publish(Bool(data=True))
        deadline = start + self.p('approach_timeout')
        reason = 'timeout'
        try:
            while self.now() < deadline:
                gone = self.vln_gone(start)
                if gone and not self.vln_stop:
                    self.nav.get_logger().warn(f'LightNav-0 {gone}')
                    return False
                if self.vln_heard is None:      # its approach time starts with its first answer
                    deadline = self.now() + self.p('approach_timeout')
                if self.vln_stop:
                    reason = 'stop flag'
                    break
                d = self.object_distance()
                if d is not None and d <= self.p('arrive_distance'):
                    reason = f'object {d:.2f} m away'
                    break
                self.spin(0.1)
        finally:
            self.stop_vln()
        self.log(f'LightNav-0 approach finished: {reason}')
        robot = self.robot_pose()
        if gap0 is not None and robot is not None and front_gap(robot, self.target_obj()) > gap0 + 0.1:
            self.nav.get_logger().warn('LightNav-0 ended farther from the object than it started')
            return False
        return True

    def park_close(self):
        """The last centimetres Nav2 keeps free: straight ahead at park_speed until park_gap is left (the
        LiDAR in the robot's lane, or the object's place on the map for one too low for the LiDAR), it
        stops getting closer (the collision monitor holds it) or park_time is up."""
        obj = self.target_obj()
        gap = self.p('park_gap')
        creep = Twist()
        creep.linear.x = float(self.p('park_speed'))
        start = best_at = self.now()
        best, reason = math.inf, 'time is up'
        try:
            while self.now() < start + self.p('park_time'):
                ahead, at = self.lane_free
                if self.now() - at > 0.5:
                    reason = 'no LiDAR scan'
                    break
                robot = self.robot_pose()
                left = min(ahead, front_gap(robot, obj)) if robot else ahead
                if left <= gap:
                    reason = f'{max(left, 0.0):.2f} m left'
                    break
                if left < best - 0.01:
                    best, best_at = left, self.now()
                elif self.now() - best_at > 3.0:
                    reason = f'no closer than {best:.2f} m'
                    break
                self.park_pub.publish(creep)
                self.spin(0.1)
        finally:
            self.park_pub.publish(Twist())
        self.log(f'parked: {reason}')

    def close_enough(self):
        """The robot's front is within the object's safe gap (+ 0.15 m) of it."""
        robot = self.robot_pose()
        if robot is None or self.target_xy is None:
            return False
        obj = self.target_obj()
        return front_gap(robot, obj) <= gap_needed(obj, self.p('min_gap'), self.p('low_gap')) + 0.15

    def object_distance(self):
        """Distance from the camera to the latest target pose (≤ 1 s old), or None."""
        recent = [p for t, p in self.target_poses if self.now() - t <= 1.0]
        pose = self.robot_pose() if recent else None
        if pose is None:
            return None
        cam = (pose[0] + self.p('camera_offset') * math.cos(pose[2]),
               pose[1] + self.p('camera_offset') * math.sin(pose[2]))
        return math.dist(cam, recent[-1])

    def stop_vln(self):
        self.enable_pub.publish(Bool(data=False))
        self.instr_pub.publish(String(data=''))

    def state_arrived(self):
        self.play('arrived.wav')
        return self.rest()

    def state_failed(self):
        return self.rest()

    def rest(self):
        """Show how it ended for idle_after s, unless there is something to do already."""
        end = time.monotonic() + self.p('idle_after')
        while self.request is None and self.preview is None and time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        return 'IDLE'

    # ---------------------------------------------------------------- failures

    def fail(self, reason, go_home=True):
        """Return to the start pose (unless asked not to), play failed.wav, end in FAILED."""
        self.nav.get_logger().error(f'mission failed: {reason}')
        self.deadline = None                   # the way home has its own goal limits
        self.state = 'FAILED'
        self._end('FAILED', reason)
        self._publish_state()
        self.stop_vln()
        robot = self.robot_pose() if go_home and self.localized() else None
        if robot and self.start_pose and part_of(robot[0]) == part_of(self.start_pose[0]):
            self.set_speed(self.p('normal_speed'))
            while True:
                try:
                    if not self.go_to(*self.start_pose, on_tick=lambda: 'stop' if self.request else None) \
                            and not self.request:
                        self.nav.get_logger().error('could not get back to the start pose')
                    break
                except Paused:
                    self.wait_unpaused()
        self.play('failed.wav')
        return 'FAILED'

    def wait_unpaused(self):
        """Stop the Nav2 task and the VLN, then wait (cancel still works) until the pause is off."""
        if not self.nav.isTaskComplete():
            self.nav.cancelTask()
        self.stop_vln()
        self.log('paused')
        self.pause_hit = False
        while self.held():
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if self.cancel:
                raise Cancelled()
            if self.deadline is not None and self.now() > self.deadline:
                raise TooLong()
        self.pause_hit = False
        self.log('resumed')

    def on_pause(self):
        """Wait out the pause, then run the same state again (or another one: _on_map_event)."""
        self.wait_unpaused()
        nxt, self.redirect = self.redirect or self.state, None
        return nxt

    def on_cancel(self):
        self.nav.get_logger().warn('mission cancelled')
        self._end('CANCELLED')
        self.cancel = False
        self.deadline = None
        if not self.nav.isTaskComplete():
            self.nav.cancelTask()
        self.stop_vln()
        self.set_speed(self.p('normal_speed'))
        return 'IDLE'


def main():
    rclpy.init()
    mission = MissionControl()
    try:
        mission.run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():                  # after Ctrl+C the context is gone and publishing raises
            mission.stop_vln()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
