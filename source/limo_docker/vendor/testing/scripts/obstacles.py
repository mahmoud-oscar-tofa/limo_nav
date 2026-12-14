#!/usr/bin/env python3
"""Moving objects and obstacles lower than the LiDAR (limo_nav2 live_map, depth_obstacles, bump_guard).

Start: the robot on the start mark, localized (localization job), facing +x of the map. The spot is
straight ahead between the robot and the goal (defaults: spot 1.5 m, goal 3 m ahead).

  box   a box the LiDAR sees (taller than 0.12 m) stands on the spot. PASS: the global costmap has
        it as an obstacle, and the robot drives around it to the goal without a bump. Starts by
        clearing the virtual walls bump_guard marked before (a clean start for the three parts).
  gone  the box has been taken away; the robot is still at the goal. PASS: it drives back to the start
        without a bump and the costmap is free at the spot again (the map follows moving objects).
  low   a board lower than the LiDAR (under 0.10 m, e.g. a 5-8 cm plank) lies across the way at the
        spot. PASS: it is marked in /map_live, by the depth camera before the robot gets there
        (depth_obstacles) or after running into it (bump_guard: marks it, backs up), and the robot
        reaches the goal by going around it, then drives back to the start around it.
  stick a stick (3-4 cm high) lies across the way at the spot. PASS as low; a bump is reported
        (only the depth camera can see a stick this low before the robot gets there).
  wall  something across the way that neither the LiDAR nor the camera sees (a glass pane; in the
        simulation a wall with no visual). PASS: limo_safety's stall_guard stops the robot
        (/safety/stall_event: told to move, the scans show it does not), bump_guard marks it and
        backs out, and the robot reaches the goal around it and drives back.
  low, stick and wall start by clearing the marks of earlier runs (live_map's ~/clear_virtual).

  python3 scripts/obstacles.py box  --spot 1.5,0 --goal 3,0
  python3 scripts/obstacles.py gone --spot 1.5,0
  python3 scripts/obstacles.py low  --spot 1.5,0 --goal 3,0
  python3 scripts/obstacles.py stick --spot 1.5,0 --goal 3,0
  (simulation: add --ros-args -p use_sim_time:=true)
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PolygonStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from common import Sensors, init, result, spin_for, wait_for
from nav_goals import go, set_speed

# /global_costmap/costmap is an OccupancyGrid: Nav2 maps its costs to 0..100 (99 = inscribed, 100 = lethal)
LETHAL = 99
FREE_BELOW = 50    # half-way: inflation around an obstacle is higher right next to it


class Costmap:
    """Latest global costmap (as Nav2 publishes it: an OccupancyGrid, 1 Hz), or another grid."""

    def __init__(self, node, topic='/global_costmap/costmap', latched=False):
        self.msg = None
        durability = DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE
        qos = QoSProfile(depth=1, durability=durability, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, topic, self.on_msg, qos)

    def on_msg(self, msg):
        self.msg = msg

    def cost_near(self, x, y, radius=0.3):
        """Highest cost (0..100) within radius of (x, y); None if all unknown. The LiDAR only sees the
        side of a box that faces it, so look around the spot, not only at its middle."""
        m = self.msg
        if m is None:
            return None
        i = m.info
        best = None
        steps = int(radius / i.resolution)
        cx = int((x - i.origin.position.x) / i.resolution)
        cy = int((y - i.origin.position.y) / i.resolution)
        for dy in range(-steps, steps + 1):
            for dx in range(-steps, steps + 1):
                c, r = cx + dx, cy + dy
                if 0 <= c < i.width and 0 <= r < i.height:
                    v = m.data[r * i.width + c]
                    if v >= 0:
                        best = max(best or 0, v)
        return best


def clear_virtual(nav):
    """Remove the virtual walls bump_guard marked (live_map's ~/clear_virtual)."""
    client = nav.create_client(Trigger, '/live_map/clear_virtual')
    if not client.wait_for_service(timeout_sec=5.0):
        print('   live_map not running: virtual walls not cleared', flush=True)
        return
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(nav, future, timeout_sec=5.0)
    print(f'   {future.result().message if future.done() else "clear_virtual did not answer"}', flush=True)


def point(text):
    x, y = (float(v) for v in text.split(','))
    return x, y


def false_bumps(bumps):
    """Nothing lower than the LiDAR is in the way in box and gone: a bump there is a false alarm."""
    return f', {len(bumps)} FALSE BUMP(S): bump_guard marked a wall where there is none' if bumps else ''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('part', choices=['box', 'gone', 'low', 'stick', 'wall'])
    parser.add_argument('--spot', type=point, default=(1.5, 0.0), help='x,y of the box / low board (map)')
    parser.add_argument('--goal', type=point, default=(3.0, 0.0), help='x,y of the goal (map)')
    parser.add_argument('--start', type=point, default=(0.0, 0.0), help='x,y of the start mark (map)')
    args = parser.parse_args(init(sys.argv))

    nav = BasicNavigator('obstacles_test')
    sensors = Sensors(nav)
    costmap = Costmap(nav)
    live_map = Costmap(nav, '/map_live', latched=True)     # what live_map keeps: low obstacles, virtual walls
    bumps = []
    nav.create_subscription(PolygonStamped, '/nav/bump', bumps.append, 10)
    stalls = []
    nav.create_subscription(String, '/safety/stall_event', stalls.append, 10)
    nav.nav_to_pose_client.wait_for_server()
    if not wait_for(nav, lambda: sensors.map_pose() is not None and costmap.msg is not None, 30.0):
        raise SystemExit('no TF map -> base_link or no /global_costmap/costmap')
    set_speed(nav, 0.35)
    sx, sy = args.spot
    gx, gy = args.goal
    heading = math.atan2(gy - args.start[1], gx - args.start[0])
    ok = True

    if args.part == 'box':
        clear_virtual(nav)
        print(f'box: looking for the box at ({sx:.2f}, {sy:.2f})', flush=True)
        wait_for(nav, lambda: (costmap.cost_near(sx, sy) or 0) >= LETHAL, 10.0)
        cost = costmap.cost_near(sx, sy) or 0
        seen = cost >= LETHAL
        print(f'   {"seen" if seen else "NOT SEEN"}: cost {cost} at the spot', flush=True)
        print(f'box: driving around it to ({gx:.2f}, {gy:.2f})', flush=True)
        row = go(nav, sensors, (gx, gy, heading))
        result('obstacles', part='box', seen=seen, cost=cost, reached=row[0], time_s=row[1], pos_err_m=row[2],
               bumps=len(bumps))
        ok = seen and row[0] and not bumps
        print(('PASS' if ok else 'FAIL') + f': box {"seen" if seen else "not seen"}, goal '
              f'{"reached" if row[0] else "not reached"}{false_bumps(bumps)}', flush=True)

    elif args.part == 'gone':
        before = costmap.cost_near(sx, sy) or 0
        print(f'gone: cost at the spot before {before}; driving back to the start', flush=True)
        row = go(nav, sensors, (*args.start, heading))
        spin_for(nav, 2.0)
        after = costmap.cost_near(sx, sy) or 0
        cleared = after < FREE_BELOW
        print(f'   cost at the spot now {after}: {"cleared" if cleared else "STILL AN OBSTACLE"}', flush=True)
        result('obstacles', part='gone', cost_before=before, cost_after=after, cleared=cleared,
               reached=row[0], time_s=row[1], pos_err_m=row[2], bumps=len(bumps))
        ok = cleared and row[0] and not bumps
        print(('PASS' if ok else 'FAIL') + f': spot {"cleared" if cleared else "not cleared"} '
              f'(cost {before} -> {after}), start {"reached" if row[0] else "not reached"}'
              f'{false_bumps(bumps)}', flush=True)

    else:
        part = args.part
        thing = {'low': 'low board', 'stick': 'stick', 'wall': 'invisible wall'}[part]
        clear_virtual(nav)
        print(f'{part}: driving to ({gx:.2f}, {gy:.2f}) over the {thing} at ({sx:.2f}, {sy:.2f})', flush=True)
        row = go(nav, sensors, (gx, gy, heading))
        spin_for(nav, 1.0)
        n = len(bumps)
        marked = (live_map.cost_near(sx, sy) or 0) >= 100
        how = (f'marked after {n} bump(s)' if n else 'seen by the depth camera') if marked else 'NOT MARKED'
        print(f'   {thing} {how}', flush=True)
        result('obstacles', part=part, marked=marked, bumps=n, reached=row[0], time_s=row[1], pos_err_m=row[2])
        print(f'{part}: back to the start, around it', flush=True)
        back = go(nav, sensors, (*args.start, heading))
        result('obstacles', part=f'{part}_back', bumps=len(bumps), reached=back[0], time_s=back[1],
               pos_err_m=back[2])
        ok = marked and row[0] and back[0]
        extra = ''
        if part == 'wall':
            ok = ok and bool(stalls)
            extra = f'; stall_guard stopped it {len(stalls)} time(s)' if stalls else '; stall_guard NEVER stopped it'
            result('obstacles', part='wall_stalls', stalls=len(stalls))
        print(('PASS' if ok else 'FAIL') + f': {thing} {how}; goal {"reached" if row[0] else "not reached"}, '
              f'back {"reached" if back[0] else "not reached"}{extra}', flush=True)

    set_speed(nav, 0.5)
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
