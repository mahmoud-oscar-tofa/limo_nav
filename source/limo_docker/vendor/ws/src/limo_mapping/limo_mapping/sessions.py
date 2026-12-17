"""Keeps one map while the robot is carried around, switched on somewhere else, or maps a second room.

slam_toolbox can only map in one go: it trusts the odometry, so a robot that is picked up and put
down elsewhere draws the room a second time on top of the first. This node sits between slam_toolbox
and everything else:

    slam_toolbox: /map_slam, frame slam_map  ->  sessions: /map, frame map  ->  Nav2, missions, the UI
    TF:  map -> slam_map (here) -> odom_fused (slam_toolbox) -> odom -> base_footprint

- Carried away: scans that do not fit the ones before (sessions_core.JumpDetector), or a call of
  ~/moved. The map as it was before the jump is frozen, slam_toolbox starts an empty one, and the
  scan is looked up on the frozen map. Found: the new piece is laid exactly where it belongs.
- Turned or slipped bit by bit: every second the scan is compared with the map (sessions_core.FitCheck).
  Three times in a row it does not fit, or a place close by fits clearly better: the same as carried
  away, with the last map that did fit. That place close by is tried first, then the whole map.
- Lost while it drives itself (wheel slip, a fast turn the scan matcher got wrong): it is not taken
  off the map. SLAM starts over at the place the robot was last sure of, and what it maps from then on
  is drawn there at once, on top of the map (status "lost", "carried": false), so exploring goes on.
  The scan is looked up around that place meanwhile; found, the new part moves onto the map where it
  fits. Not found within give_up s: it maps on from there ("localized"), and align() takes out what is
  left as soon as the two fit clearly better a little apart.
- Carried by hand and not found exactly within give_up s: it maps on, on the map it was on, from the most
  likely place: the best one the search found if it fits at all (verdict.lost), else where it was picked up.
  The page keeps showing the map; align() and the joining correct it. Only without either it maps a piece
  of its own, "separate": the k-th piece lies k * FAR metres off in the map frame, so nothing mixes them
  up. Carried away again: the piece is kept, and the robot is looked up on every piece there is.
- Every few seconds the surroundings of the robot are compared with all other pieces. Two that overlap
  clearly, twice in a row at the same place, are joined, whichever of them the robot is on.
- base_map: start from a saved map (save_map or join_maps) instead of an empty one; the robot first
  finds itself on it, and what it sees from then on is added.
- /map/open changes the map while everything keeps running: an empty one, or a saved one.
- While a base map is there the pose is checked against it and small drift is taken out.

Publishes:
  /map (OccupancyGrid, latched): frozen map and current piece as one. Furniture is in it.
  /localization/status (String, JSON, latched): like relocalize; state searching, localized, lost
    (just moved, looking it up) or separate (on a piece of its own, not joined yet)
  /map/sessions (String, JSON, latched): {"session": n, "separate": bool, "joined": n, "single": bool,
    "pieces": n} (pieces: the map and everything that is not joined to it yet)
  /map/event (String, JSON): {"event": "separate", "part": k}, {"event": "joined", "part": k,
    "transform": [dx, dy, dyaw]} (what was recorded on piece k, sessions_core.part_of, moves by it),
    {"event": "dropped", "part": k}, {"event": "opened", "map": path} (another map from now on; path
    '': an empty one)
Listens to /map/open (String, JSON): {"map": "/data/maps/room"} (no extension), or {"map": ""}
  ~/moved (std_srvs/Trigger): I have just moved the robot by hand
"""
import array
import json
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Reset
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

from limo_mapping.relocalize_core import Verdict, by_landmarks, global_search, local_search, scan_points, subsample
from limo_mapping.sessions_core import (FAR, IDENTITY, FitCheck, JumpDetector, Layer, cloud_around, compose, invert,
                                        match_cloud, merge, model_of, moved, read_map, same_place, wall_direction)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
COSTMAPS = ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Piece:
    """A frozen piece of map, in the map frame, ready to look the robot up on."""

    def __init__(self, layer):
        self.layer = layer
        self.model, self.partial = model_of(layer), model_of(layer, partial=True)
        self.direction = wall_direction(layer.occupied(), layer.res)


class Sessions(Node):
    def __init__(self):
        super().__init__('sessions')
        p = lambda name, value: self.declare_parameter(name, value).value   # noqa: E731
        self.map_frame, self.slam_frame = p('map_frame', 'map'), p('slam_frame', 'slam_map')
        self.odom_frame, self.base_frame = p('odom_frame', 'odom_fused'), p('base_frame', 'base_footprint')
        self.give_up = p('give_up', 8.0)            # s of looking it up before it starts a separate piece
        self.join_period = p('join_period', 3.0)    # s between attempts to join
        self.align_period = p('align_period', 5.0)  # s between checks of the pose against the base map
        self.verdict = Verdict(good=p('good', 0.5), lost=p('lost', 0.3), better=p('better', 0.15),
                               margin=p('margin', 0.06))
        base_map = p('base_map', '')

        self.lock = threading.RLock()
        self.pieces = {0: Piece(read_map(base_map))} if base_map else {}    # 0: the map, k: not joined to it yet
        self.part = 0                       # the piece the robot is on
        self.overlaps = {}                  # piece -> where it seems to lie, seen once so far
        self.hint = None                    # lost, but probably here (map frame)
        self.best_seen = None               # (Match, part): the best place found while lost, even if not sure
        self.last_guess = None              # (pose, part): where it was last sure of, when it got lost
        self.live = None                    # slam_toolbox's map of this session, in slam_map
        self.history = deque(maxlen=4)      # (receive time, Layer): the map before a jump
        self.at = IDENTITY                  # slam_map in map
        self.session, self.joined = 1, 0
        self.state = 'searching' if self.pieces else 'localized'
        self.text = 'looking where the robot is on the saved map' if self.pieces else 'mapping from here'
        self.score = 0.0
        self.since = time.monotonic()       # ... this state
        self.aligned = self.compared = self.tuned = 0.0     # when: align, try_join, fine_tune
        self.ignore_until = 0.0             # maps slam_toolbox still sends from before a reset
        self.jump = None                    # time of the last scan before a jump, not handled yet
        self.detector = JumpDetector()
        self.check = FitCheck(good=self.verdict.good, low=self.verdict.lost, better=self.verdict.better)
        self.scan = None                    # (points in base_footprint, stamp)
        self.opening = None                 # path of the map to change to ('': an empty one)
        self.carried = False                # lost while the wheels were not driven: picked up and moved
        self.placed = False                 # lost, but the new session is drawn at its best guess already
        # mapping on from a guess (carried or slipped, not found exactly): what it maps is shown, but not
        # merged into the piece below for good until the scan is seen to fit that piece (align). Otherwise every
        # wrong guess stays in the map, turned or shifted, and the walls come out twice
        self.unsure = False
        self.driven_at = -math.inf          # when the wheels were last told to move (/cmd_vel)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.tf_out = StaticTransformBroadcaster(self)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.status_pub = self.create_publisher(String, '/localization/status', LATCHED)
        self.correction_pub = self.create_publisher(String, '/odom/correction', 10)
        self.sessions_pub = self.create_publisher(String, '/map/sessions', LATCHED)
        self.event_pub = self.create_publisher(String, '/map/event', 10)
        scans, checks, calls = (MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup(),
                                ReentrantCallbackGroup())
        self.reset_client = self.create_client(Reset, '/slam_toolbox/reset', callback_group=calls)
        self.clear_clients = [self.create_client(ClearEntireCostmap, n, callback_group=calls) for n in COSTMAPS]
        self.create_subscription(OccupancyGrid, p('slam_topic', '/map_slam'), self.on_map, LATCHED,
                                 callback_group=scans)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=scans)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10, callback_group=calls)
        self.create_service(Trigger, '~/moved', self.on_moved, callback_group=calls)
        self.create_subscription(String, '/map/open', self.on_open, 10, callback_group=calls)
        self.create_timer(1.0, self.tick, callback_group=checks)
        self.send_tf()
        self.publish_map()
        self.publish_status()

    # -------------------------------------------------- input

    def on_map(self, msg):
        now = time.monotonic()
        if now < self.ignore_until or msg.info.width == 0:
            return
        i = msg.info
        grid = np.array(msg.data, dtype=np.int8).reshape(i.height, i.width)
        layer = Layer(grid, i.resolution, i.origin.position.x, i.origin.position.y)
        with self.lock:
            self.live = layer
            if self.jump is None:
                self.history.append((now, layer))
            if self.state in ('localized', 'separate') or self.placed:
                self.publish_map()

    def on_cmd(self, msg):
        if abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.05:
            self.driven_at = time.monotonic()

    def driving(self):
        """The wheels were driven in the last 2 s: a scan that jumps is the robot's own mistake (slip, a
        fast turn), not someone carrying it away."""
        return time.monotonic() - self.driven_at < 2.0

    def on_scan(self, msg):
        laser = self.lookup(self.base_frame, msg.header.frame_id, Time())
        stamp = Time.from_msg(msg.header.stamp)
        odom = self.lookup(self.odom_frame, self.base_frame, stamp)
        if laser is None or odom is None:
            return
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, laser)
        with self.lock:
            self.scan = (pts, stamp)
            before = self.detector.update(pts, odom, time.monotonic())
            if before is not None and self.jump is None and self.state in ('localized', 'separate'):
                self.jump = before

    def on_moved(self, request, response):
        with self.lock:
            if self.state in ('localized', 'separate') and self.jump is None:
                self.jump = time.monotonic() - 3.0
                self.told = True
        response.success, response.message = True, 'looking up where the robot is now'
        return response

    told = False        # ~/moved: do not ask the map whether the robot really moved

    def on_open(self, msg):
        try:
            self.opening = str(json.loads(msg.data)['map'])
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f'/map/open ignored: {e!r}')

    # -------------------------------------------------- every second

    def tick(self):
        if self.opening is not None:
            path, self.opening = self.opening, None
            self.open_map(path)
        with self.lock:
            scan, state, jump = self.scan, self.state, self.jump
        if scan is None or len(scan[0]) < 20:
            return
        if jump is not None:
            self.on_jump(jump, *scan)
        elif state in ('searching', 'lost'):
            self.look_up(*scan)
        elif self.still_fits(*scan) and not self.try_join(scan[1]):
            self.align(*scan)
        self.publish_status()

    def still_fits(self, pts, stamp):
        """Compare the scan with the map; False once the robot is lost (it is then looked up)."""
        pose = self.lookup(self.slam_frame, self.base_frame, stamp)
        if pose is None:
            return True                     # no pose for this scan (yet): the next one
        score, lost = self.check.update(self.live, pts, pose)
        if score is not None:
            self.score = score
        if not lost and score is not None and score >= self.verdict.good:
            self.fine_tune(pts, pose)
        if lost:
            near = self.check.near
            self.lose(self.check.trusted, f'what the LiDAR sees does not fit the map ({score:.2f}): looking up where it is',
                      hint=compose(self.at, (near.x, near.y, near.yaw)) if near else None)
        return not lost

    def fine_tune(self, pts, pose):
        """Every 2 s: does the scan fit the last map it fitted (FitCheck.trusted) better a few cm or a degree
        or two away? Then the odometry has drifted by that much, which slam_toolbox's matching let pass: tell
        gyro_odom (/odom/correction, in the robot's frame), which takes half of it back. Small errors no
        longer add up, and the map is not moved, only the robot on it."""
        if time.monotonic() - self.tuned < 2.0 or self.check.trusted is None or self.state not in ('localized', 'separate'):
            return
        self.tuned = time.monotonic()
        model, pts = self.check.model(self.check.trusted), subsample(pts, 300)
        now = model.score(pts, pose)
        # only small steps: the jumps of 20-30 cm the wider search made shifted slam_toolbox's scans too, and
        # every wall came out twice. Bigger errors are FitCheck's (lost, look up)
        near = local_search(model, pts, pose, xy=0.1, xy_step=0.025, ang=math.radians(3), ang_step=math.radians(0.5))
        need, reach, turn = 0.04, 0.1, math.radians(3)
        if near.score < max(now + need, self.verdict.good):
            return                          # no clearly better place: noise, not drift
        d = compose(invert(pose), (near.x, near.y, near.yaw))
        if math.hypot(d[0], d[1]) > reach or abs(d[2]) > turn:
            return                          # that is no drift: FitCheck deals with it
        if math.hypot(d[0], d[1]) > 0.05 or abs(d[2]) > math.radians(1.5):
            self.get_logger().info(f'drift of {math.hypot(d[0], d[1]):.2f} m, {math.degrees(d[2]):.1f} deg found '
                                   f'(fits {now:.2f} -> {near.score:.2f}): correcting')
        self.correction_pub.publish(String(data=json.dumps({'dx': d[0], 'dy': d[1], 'dyaw': d[2]})))

    def open_map(self, path):
        """Change to the saved map at path, or ('') to an empty one, with everything still running."""
        try:
            layer = read_map(path) if path else None
        except Exception as e:  # noqa: BLE001 - a bad file must not cost the map that is there
            self.get_logger().error(f'map {path} not opened: {e!r}')
            return
        with self.lock:
            self.pieces = {0: Piece(layer)} if layer else {}
            self.part, self.hint = 0, None
            self.overlaps.clear()
            self.at, self.jump, self.joined, self.told = IDENTITY, None, 0, False
            # lost: look_up starts the empty map as soon as slam_toolbox has sent its first one
            self.set_state('searching' if path else 'lost',
                           'looking where the robot is on the saved map' if path else 'starting an empty map')
            self.event({'event': 'opened', 'map': path})
        self.publish_status()
        self.restart_slam()
        with self.lock:
            self.session = 1                # slam_toolbox's pose graph is this map's only one again
            self.jumped()
        self.get_logger().info(f'map: {path or "an empty one"}')

    def on_jump(self, before, pts, stamp):
        """The scans do not fit the ones before: freeze the map from before and start a new session,
        unless the current pose still fits that map (someone walked past close by)."""
        with self.lock:
            old = [layer for t, layer in self.history if t <= before] or [layer for _, layer in self.history][:1]
            layer = old[-1] if old else None
        pose = self.lookup(self.slam_frame, self.base_frame, stamp)
        told, self.told = self.told, False
        if layer is not None and pose is not None and not told:
            score = model_of(layer).score(pts, pose)
            if score >= self.verdict.good:
                self.get_logger().info(f'the view changed at once, but the map still fits ({score:.2f})')
                self.jump = None
                return
        self.lose(layer, 'moved by hand: looking up where it is' if told or not self.driving() else
                  'the view jumped while driving: looking up where it is', told=told)

    def lose(self, layer, text, hint=None, told=False):
        """Keep layer (SLAM's map from when the pose was still right) and look the robot up on it, first
        at hint, a pose on the map. Driving itself: the new session is drawn at hint (else where the robot
        thought it was) at once, and mapping goes on there."""
        self.get_logger().warn(text)
        carried = told or not self.driving()
        guess = hint or self.lookup(self.map_frame, self.base_frame, Time())
        with self.lock:
            self.carried = carried
            here = self.pieces.get(self.part)
            if here is None and self.part and (layer is None or len(layer.occupied()) < 60):
                self.event({'event': 'dropped', 'part': self.part})     # too little to ever find its place
            elif layer is not None and self.unsure and here is not None:
                self.get_logger().warn('what was mapped since the last guess is left out: it never fitted the map')
            elif layer is not None:
                self.pieces[self.part] = Piece(merge(here.layer, layer, self.at) if here else moved(layer, self.at))
            self.unsure = False
            self.hint = hint
            self.best_seen = None
            self.last_guess = (guess, self.part) if guess is not None else None
            self.overlaps.clear()
            self.score = 0.0
            self.set_state('lost', text)
        self.publish_status()               # missions stop their goals on it; explore only when carried
        self.restart_slam()
        self.jump = None
        if not carried and guess is not None:
            self.place_at(guess)

    def place_at(self, guess):
        """Draw the new session so that the robot stands at guess (map frame): it stays where it was on
        the page and goes on mapping there. slam_toolbox starts its new map where odom is now."""
        odom = self.lookup(self.odom_frame, self.base_frame, Time())
        if odom is None:
            return False
        with self.lock:
            self.at, self.hint, self.placed = compose(guess, invert(odom)), guess, True
            self.unsure = self.part in self.pieces  # a guess on a map that is there: not merged until it fits
            self.text = 'lost while driving: mapping on where it was, looking up the exact place'
        self.jumped()
        return True

    def look_up(self, pts, stamp):
        """Where does this scan fit on the pieces there are? After give_up s: nowhere, map a new one."""
        if self.live is None:               # slam_toolbox has not started (over) yet: give_up counts from then
            self.since = time.monotonic()
            return
        waited = time.monotonic() - self.since
        here = self.pieces.get(self.part)
        if self.hint is not None and here is not None:
            # wide around the hint (the last pose that fitted): a turn measured wrongly is often 20 degrees or more
            # off, and a global search in a room that looks alike from several places may find a wrong one
            near = local_search(here.partial, pts, self.hint, xy=0.6, xy_step=0.05, ang=math.radians(35),
                                ang_step=math.radians(1))
            fits = near.score >= self.verdict.good
            if fits:                        # the walls fit; do the legs stand right too?
                near = by_landmarks(here.partial, pts, near)
            if fits and self.anchor(near, self.part, stamp, 'put back where the LiDAR fits the map'):
                return
            if not fits or waited > 6.0:
                self.hint = None
        elif self.pieces and self.detector.settled(time.monotonic()):
            # (match, piece) on every piece, the best first. Two places that fit about as well: not sure
            found = sorted(((m, k) for k, piece in self.pieces.items() for m in global_search(piece.model, pts) if m),
                           key=lambda f: -f[0].score)
            best, part = found[0] if found else (None, 0)
            if self.verdict.accept_global(best, found[1][0] if len(found) > 1 else None):
                if self.anchor(best, part, stamp, 'found on the map'):
                    return
            elif best is not None:
                self.text = f'best place so far fits {best.score:.2f}'
                if self.best_seen is None or best.score > self.best_seen[0].score:
                    self.best_seen = (best, part)
        if self.placed and waited > self.give_up:
            with self.lock:                 # its own mistake: map on from the guess, align() corrects it
                self.hint = None
                self.unsure = self.part in self.pieces
                self.set_state('separate' if self.part else 'localized',
                               'not found again exactly: mapping on from where it was')
                self.placed = False
                self.jumped()
            return
        if self.pieces and waited > self.give_up and self.on_main_map():
            return
        if not self.pieces or waited > self.give_up:
            with self.lock:
                self.hint = None
                if not self.pieces:         # moved before there was any map: start over here
                    self.part, self.at = 0, IDENTITY
                    self.set_state('localized', 'mapping from here')
                else:
                    self.part = max(self.pieces) + 1
                    self.at = (FAR * self.part, 0.0, 0.0)
                    self.set_state('separate', 'not on the map: mapping this part until the two overlap')
                    self.event({'event': 'separate', 'part': self.part})
                self.jumped()

    def on_main_map(self):
        """Carried and not found exactly: map on, on the map it was on, from the most likely place (the best
        one the search found, if it fits at all, else where it was last sure of) rather than as a piece far
        off: the page keeps showing the map, and align() and the joining take out what is wrong."""
        seen = self.best_seen if self.best_seen and self.best_seen[0].score >= self.verdict.lost else None
        where, part = ((seen[0].x, seen[0].y, seen[0].yaw), seen[1]) if seen else (self.last_guess or (None, 0))
        if where is None or part not in self.pieces or not self.place_at(where):
            return False
        with self.lock:
            self.part, self.hint, self.placed, self.unsure = part, None, False, True
            self.set_state('separate' if part else 'localized',
                           'not found exactly: mapping on the map from where it most likely is'
                           + (f' (fits {seen[0].score:.2f})' if seen else ' (where it was picked up)'))
            self.jumped()
        return True

    def try_join(self, stamp):
        """Do the robot's surroundings overlap another piece, twice in a row at the same place? Join them."""
        others = sorted(k for k in self.pieces if k != self.part)
        if not others or time.monotonic() - self.compared < self.join_period:
            return False
        self.compared = time.monotonic()
        live, pose = self.live, self.lookup(self.slam_frame, self.base_frame, stamp)
        if live is None or pose is None:
            return False
        cloud = cloud_around(live, pose)
        if len(cloud) < 60:
            return False
        robot = compose(self.at, pose)
        for k in others:
            best, other = match_cloud(self.pieces[k].partial, self.pieces[k].direction, cloud)
            before = self.overlaps.pop(k, None)
            if not self.verdict.accept_global(best, other):
                continue
            t = self.overlaps[k] = compose((best.x, best.y, best.yaw), invert(robot))   # this piece -> piece k
            if before is not None and same_place(compose(before, robot), compose(t, robot)):
                self.join(k, t)
                return True
        return False

    def join(self, k, t):
        """The piece the robot is on lies at t on piece k: one piece from now on, the one with the lower number."""
        with self.lock:
            gone, keep = max(self.part, k), min(self.part, k)
            if gone == k:                   # the other one comes to the robot
                t = invert(t)
            else:
                self.at, self.part = compose(t, self.at), keep
            old = self.pieces.pop(gone, None)       # None: all of it is still in SLAM's map
            if old is not None and keep in self.pieces:
                self.pieces[keep] = Piece(merge(self.pieces[keep].layer, old.layer, t))
            elif old is not None:
                self.pieces[keep] = Piece(merge(Layer(np.full((1, 1), -1, np.int8), old.layer.res, t[0], t[1]),
                                                old.layer, t))
            self.joined += 1
            self.overlaps.clear()
            self.set_state('separate' if self.part else 'localized', 'two parts overlap: joined')
            self.event({'event': 'joined', 'part': gone, 'transform': list(t)})
            self.jumped()
        self.get_logger().info(f'piece {gone} joined to piece {keep}')

    def align(self, pts, stamp):
        """Take out drift between this session and the frozen piece below it."""
        here = self.pieces.get(self.part)
        if here is None or time.monotonic() - self.aligned < self.align_period:
            return
        self.aligned = time.monotonic()
        pose = self.lookup(self.map_frame, self.base_frame, stamp)
        if pose is None:
            return
        score = here.partial.score(pts, pose)
        if self.unsure:                     # on a guess: wider, until the scan fits the map below
            few = subsample(pts, 150)
            near = local_search(here.partial, few, pose, xy=1.0, xy_step=0.1, ang=math.radians(30),
                                ang_step=math.radians(2))
            near = local_search(here.partial, pts, (near.x, near.y, near.yaw))
            if near.score >= self.verdict.good:
                near = by_landmarks(here.partial, pts, near)
        else:
            near = local_search(here.partial, pts, pose, xy=0.4, xy_step=0.05, ang=math.radians(10),
                                ang_step=math.radians(1))
        if self.verdict.correct(score, near):
            self.anchor(near, self.part, stamp, f'drift of {math.dist(pose[:2], (near.x, near.y)):.2f} m taken out')
        elif self.unsure and score >= self.verdict.good:
            self.unsure = False
            self.get_logger().info(f'the guess fits the map ({score:.2f}): what it maps is kept from now on')

    # -------------------------------------------------- changes

    def anchor(self, match, part, stamp, text):
        """The robot stands at match on piece part: lay slam_map so that it does."""
        slam = self.lookup(self.slam_frame, self.base_frame, stamp)
        if slam is None:
            return False
        with self.lock:
            self.at, self.part, self.hint = compose((match.x, match.y, match.yaw), invert(slam)), part, None
            self.placed = self.unsure = False
            self.score = match.score
            self.overlaps.clear()
            self.set_state('separate' if part else 'localized', text)
            self.jumped()
        self.get_logger().info(f'{text}: ({match.x:.2f}, {match.y:.2f}, {math.degrees(match.yaw):.0f} deg), '
                               f'fits {match.score:.2f}')
        return True

    def restart_slam(self):
        """An empty map in slam_toolbox; its first scan then starts a new slam_map."""
        with self.lock:
            self.live = None
            self.check.reset()
            self.history.clear()
            self.session += 1
            self.ignore_until = math.inf
        done = threading.Event()
        if self.reset_client.wait_for_service(timeout_sec=3.0):
            self.reset_client.call_async(Reset.Request()).add_done_callback(lambda _: done.set())
        if not done.wait(5.0):
            self.get_logger().error('slam_toolbox did not reset: the map may be drawn twice')
        self.ignore_until = time.monotonic() + 0.5
        self.since = time.monotonic()

    def jumped(self):
        """map -> base_footprint has just changed: tell TF, redraw, forget obstacles at the old place."""
        self.send_tf()
        self.publish_map()
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def set_state(self, state, text):
        self.state, self.text, self.since = state, text, time.monotonic()

    # -------------------------------------------------- output

    def lookup(self, target, source, stamp):
        try:
            t = self.tf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.1))
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def send_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.map_frame, self.slam_frame
        t.transform.translation.x, t.transform.translation.y = float(self.at[0]), float(self.at[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.at[2] / 2), math.cos(self.at[2] / 2)
        self.tf_out.sendTransform(t)

    def publish_map(self):
        with self.lock:
            here = self.pieces.get(self.part) or (self.pieces.get(0) if self.state == 'lost' else None)
            if self.live is not None and (self.state in ('localized', 'separate') or self.placed):
                layer = merge(here.layer, self.live, self.at) if here else moved(self.live, self.at)
            else:
                layer = here.layer if here else None
        if layer is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = layer.res
        msg.info.height, msg.info.width = (int(n) for n in layer.grid.shape)
        msg.info.origin.position.x, msg.info.origin.position.y = float(layer.ox), float(layer.oy)
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', layer.grid.astype(np.int8).tobytes())
        self.map_pub.publish(msg)

    def event(self, what):
        self.event_pub.publish(String(data=json.dumps(what)))

    def publish_status(self):
        pose = self.lookup(self.map_frame, self.base_frame, Time())
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'score': round(self.score, 3), 'text': self.text,
            'carried': self.state == 'lost' and self.carried,
            'pose': [round(v, 3) for v in pose] if pose else None, 'corrections': self.session - 1})))
        self.sessions_pub.publish(String(data=json.dumps({
            'session': self.session, 'separate': self.state == 'separate', 'joined': self.joined,
            'single': self.session == 1 and not self.pieces, 'pieces': len({self.part, *self.pieces})})))


def main():
    rclpy.init()
    node = Sessions()
    executor = MultiThreadedExecutor(num_threads=4)     # scans and maps keep coming in while it searches
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
