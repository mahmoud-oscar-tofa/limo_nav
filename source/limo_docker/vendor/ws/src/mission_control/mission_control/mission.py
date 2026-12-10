"""Mission control (T9, T10): the state machine that runs a whole "find the <object>" mission.

IDLE -> COMMAND -> SEARCH -> LOCALIZE -> RETURN -> ALERT -> GUIDE -> APPROACH -> ARRIVED, or FAILED.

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
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from mission_control.logic import cost_at, handover_pose, keep_up_wait, mean_position, nearest_of_class
from target_search.progress import Progress
from target_search.search import CANCELLED, FOUND, TIMEOUT, TargetSearch, load_points

INSTRUCTION = 'Go to the {} in front and stop.'


class Cancelled(Exception):
    """Raised inside any wait when /mission/cancel arrives."""


class Paused(Exception):
    """Raised inside any wait when /safety/pause turns on during a mission."""


class TooLong(Exception):
    """Raised inside any wait once the mission has run for mission_timeout."""


ACTIVE = ('COMMAND', 'SEARCH', 'LOCALIZE', 'RETURN', 'ALERT', 'GUIDE', 'APPROACH')


class MissionControl:
    def __init__(self):
        self.nav = BasicNavigator('mission_control')
        n = self.nav
        defaults = {
            'search_points': self._share('target_search', 'config/search_points_test_area.yaml'),
            'sound_dir': self._share('mission_control', 'sounds'),
            'map_frame': 'map', 'base_frame': 'base_link',
            'normal_speed': 0.5, 'guide_speed': 0.35,
            'localize_timeout': 5.0, 'localize_lookback': 3.0, 'localize_attempts': 3, 'localize_map_range': 4.0,
            'alert_wait': 3.0, 'handover_distance': 1.5,
            'keep_up_stop': 1.5, 'keep_up_resume': 1.0, 'realert_period': 10.0, 'user_timeout': 1.0,
            'turn_and_check': False, 'check_every': 3.0,
            'arrive_distance': 0.5, 'camera_offset': 0.17, 'approach_timeout': 30.0,
            'idle_after': 5.0,
            'mission_timeout': 600.0, 'goal_stuck_time': 30.0, 'goal_time': 180.0,
        }
        for name, value in defaults.items():
            n.declare_parameter(name, value)
        self.p = lambda name: n.get_parameter(name).value  # noqa: E731

        self.state = 'IDLE'
        self.target_class = None
        self.new_target = None
        self.cancel = False
        self.start_pose = None
        self.target_poses = deque(maxlen=200)  # (receive time, (x, y)) in the map frame
        self.user = (None, 0.0)                # (distance, receive time)
        self.vln_stop = False
        self.search_index = 0
        self.result = None                     # JSON {"target", "result"} of the last mission that ended
        self.deadline = None                   # node time the running mission gives up (FAILED)
        self.objects = []                      # (class, x, y) of the object map, /objects
        self.paused = False                    # /safety/pause is on
        self.pause_hit = False                 # ... and it came during a mission state: leave that state

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = n.create_publisher(String, '/mission/state', latched)
        self.start_pub = n.create_publisher(PoseStamped, '/mission/start_pose', latched)
        self.result_pub = n.create_publisher(String, '/mission/result', latched)
        self.instr_pub = n.create_publisher(String, 'vln/instruction', 10)
        self.enable_pub = n.create_publisher(Bool, 'mpc/enable', 10)
        n.create_subscription(String, '/mission/target_class', self._on_target_class, 10)
        n.create_subscription(PoseStamped, '/mission/target_pose', self._on_target_pose, 10)
        n.create_subscription(Float32, '/user/distance', self._on_user, 10)
        n.create_subscription(String, 'vln/response', self._on_vln_response, 10)
        n.create_subscription(Empty, '/mission/cancel', self._on_cancel, 10)
        n.create_subscription(Bool, '/safety/pause', self._on_pause, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        try:
            from vision_msgs.msg import Detection3DArray
            n.create_subscription(Detection3DArray, '/objects', self._on_objects, latched)
        except ImportError:    # no vision_msgs: no object map either
            pass
        n.create_timer(1.0, self._publish_state)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, n)
        self.param_client = n.create_client(SetParameters, '/controller_server/set_parameters')
        self.search = TargetSearch(n, load_points(self.p('search_points')), in_range=self.target_in_range)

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

    def _end(self, result):
        """Remember how the mission ended (ARRIVED, FAILED or CANCELLED) on /mission/result."""
        self.result = json.dumps({'target': self.target_class, 'result': result})
        self.result_pub.publish(String(data=self.result))

    def _on_target_class(self, msg):
        cls = msg.data.strip()
        if not cls:
            return
        if self.state == 'IDLE':
            self.new_target = cls
        else:
            self.nav.get_logger().warn(f'ignoring target "{cls}": mission busy ({self.state})')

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
            out.append((h.hypothesis.class_id if h else d.id, d.bbox.center.position.x, d.bbox.center.position.y))
        self.objects = out

    def _on_user(self, msg):
        self.user = (msg.data, self.now())

    def _on_vln_response(self, msg):
        try:
            self.vln_stop = bool(json.loads(msg.data).get('stop', False))
        except (ValueError, AttributeError):
            pass

    def _on_cancel(self, _msg):
        if self.state != 'IDLE':
            self.cancel = True
            self.search.cancel()

    def _on_pause(self, msg):
        if msg.data and not self.paused and self.state in ACTIVE:
            self.pause_hit = True
            self.search.cancel()
        self.paused = msg.data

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
            if self.paused:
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

    def go_to(self, x, y, yaw, tries=2):
        """goToPose with one retry. True once reached; False when blocked (failed `tries` times)."""
        for attempt in range(tries):
            self.nav.goToPose(self.pose_msg(x, y, yaw))
            if self.run_task(drive=True) == TaskResult.SUCCEEDED:
                return True
            self.nav.get_logger().warn(f'goal ({x:.2f}, {y:.2f}) failed, attempt {attempt + 1}/{tries}')
            self.sleep(1.0)
        return False

    # ---------------------------------------------------------------- states

    def run(self):
        self.log('waiting for Nav2')
        self.nav.nav_to_pose_client.wait_for_server()
        self.log('ready')
        while rclpy.ok():
            try:
                if self.paused and self.state in ACTIVE:   # e.g. started while paused
                    raise Paused()
                nxt = getattr(self, 'state_' + self.state.lower())()
            except Paused:
                try:
                    nxt = self.on_pause()
                except Cancelled:
                    nxt = self.on_cancel()
            except Cancelled:
                nxt = self.on_cancel()
            except TooLong:
                nxt = self.fail(f'gave up after {self.p("mission_timeout"):.0f} s')
            if nxt != self.state:
                self.log(f'{self.state} -> {nxt}')
                self.state = nxt
                if nxt == 'ARRIVED':
                    self.deadline = None
                    self._end(nxt)
                self._publish_state()

    def state_idle(self):
        self.cancel = False
        self.pause_hit = False
        while self.new_target is None:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        self.target_class, self.new_target = self.new_target, None
        return 'COMMAND'

    def state_command(self):
        self.target_poses.clear()       # poses of an earlier target do not count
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
        known = nearest_of_class(self.objects, self.target_class, pose[:2])
        if known is not None:
            self.target_xy = known
            self.log(f'{self.target_class} already on the object map at ({known[0]:.2f}, {known[1]:.2f}): no search')
            return 'RETURN'
        return 'SEARCH'

    def look_around(self, pose):
        """While mapping, the map only covers what the front-only LiDAR has seen. Right after start
        that is the area ahead of the LiDAR, not the robot's own spot, and Nav2 cannot plan from
        outside its map. Turning a full circle maps the surroundings first."""
        try:
            costmap = self.nav.getGlobalCostmap()
        except Exception as e:  # noqa: BLE001 - without a costmap, just try the search
            self.nav.get_logger().warn(f'no global costmap ({e})')
            return
        if cost_at(costmap, pose[0], pose[1]) != 255:
            return
        self.log('robot is outside the known map: turning a full circle to map around it')
        self.nav.spin(spin_dist=2 * math.pi, time_allowance=60)
        self.run_task()

    def state_search(self):
        result, self.search_index = self.search.run(self.target_class, self.search_index, self.deadline)
        self.found_at = self.now()
        if result == CANCELLED:
            raise Cancelled() if self.cancel else Paused()
        if result == TIMEOUT:
            raise TooLong()
        if result == FOUND:
            return 'LOCALIZE'
        return self.fail(f'{self.target_class} not found')

    def state_localize(self):
        """Average the target poses heard shortly before and after the target was confirmed."""
        since = self.found_at - self.p('localize_lookback')
        deadline = self.now() + self.p('localize_timeout')
        while self.now() < deadline:
            seen = [p for t, p in self.target_poses if t >= since]
            if len(seen) >= 5 or (seen and self.now() > self.found_at + 1.0):
                self.target_xy = mean_position(seen[-10:])
                self.log(f'{self.target_class} at ({self.target_xy[0]:.2f}, {self.target_xy[1]:.2f}) from {len(seen)} poses')
                return 'RETURN'
            self.spin(0.1)
        robot = self.robot_pose()
        known = nearest_of_class(self.objects, self.target_class, robot[:2]) if robot else None
        if known and math.dist(known, robot[:2]) <= self.p('localize_map_range'):
            self.target_xy = known      # no steady target pose, but the object map has one close by
            self.log(f'{self.target_class} at ({known[0]:.2f}, {known[1]:.2f}) from the object map')
            return 'RETURN'
        self.localize_tries += 1
        if self.localize_tries >= self.p('localize_attempts'):
            return self.fail(f'{self.target_class} seen but not localized')
        self.nav.get_logger().warn('no target pose, searching again from the same point')
        return 'SEARCH'

    def state_return(self):
        if self.go_to(*self.start_pose):
            return 'ALERT'
        return self.fail('blocked on the way back', go_home=False)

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
        self.vln_stop = False
        self.instr_pub.publish(String(data=INSTRUCTION.format(self.target_class)))
        self.enable_pub.publish(Bool(data=True))
        deadline = self.now() + self.p('approach_timeout')
        reason = 'timeout'
        while self.now() < deadline:
            if self.vln_stop:
                reason = 'stop flag'
                break
            d = self.object_distance()
            if d is not None and d <= self.p('arrive_distance'):
                reason = f'object {d:.2f} m away'
                break
            self.spin(0.1)
        self.stop_vln()
        self.log(f'approach finished: {reason}')
        return 'ARRIVED'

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
        self.sleep(self.p('idle_after'))
        return 'IDLE'

    def state_failed(self):
        self.sleep(self.p('idle_after'))
        return 'IDLE'

    # ---------------------------------------------------------------- failures

    def fail(self, reason, go_home=True):
        """Return to the start pose (unless asked not to), play failed.wav, end in FAILED."""
        self.nav.get_logger().error(f'mission failed: {reason}')
        self.deadline = None                   # the way home has its own goal limits
        self.state = 'FAILED'
        self._end('FAILED')
        self._publish_state()
        self.stop_vln()
        if go_home and self.start_pose is not None:
            self.set_speed(self.p('normal_speed'))
            while True:
                try:
                    if not self.go_to(*self.start_pose):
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
        while self.paused:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if self.cancel:
                raise Cancelled()
        self.pause_hit = False
        self.log('resumed')

    def on_pause(self):
        """Wait out the pause, then run the same state again."""
        self.wait_unpaused()
        return self.state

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
