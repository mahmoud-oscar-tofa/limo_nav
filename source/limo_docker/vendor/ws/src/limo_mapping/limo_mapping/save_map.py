"""Save the map being built (also one joined from several sessions, see sessions.py):

- <name>.raw.npz: everything the LiDAR saw, furniture too. The robot finds itself on this one.
- <name>.pgm + <name>.yaml: the room without furniture, its walls straight. To look at, and for any
  tool that reads Nav2 maps.
- <name>.posegraph + <name>.data: slam_toolbox's pose graph, for localization.launch.py. Only when
  the map was made in one go: a joined map has no single pose graph, and the stack then starts from
  the .raw.npz (mapping.launch.py base_map:=).

  ros2 run limo_mapping save_map test_area --dir ~/maps
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import String

from limo_mapping.sessions_core import Layer, write_map
from limo_mapping.walls import room_walls, straighten

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def without_furniture(raw):
    """The Layer raw with straight walls and no furniture."""
    grid, segs = straighten(raw.grid, raw.res)
    clean, _ = room_walls(grid, raw.res, segs)
    return Layer(np.asarray(clean, dtype=np.int8), raw.res, raw.ox, raw.oy)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('name')
    parser.add_argument('--dir', default='.', help='output folder')
    parser.add_argument('--use-sim-time', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.name == 'new':
        sys.exit('FAIL: "new" means "no saved map": choose another name')
    base = os.path.join(os.path.abspath(os.path.expanduser(args.dir)), args.name)
    os.makedirs(os.path.dirname(base), exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('save_map')
    got = {}
    node.create_subscription(OccupancyGrid, '/map', lambda m: got.update(map=m), LATCHED)
    node.create_subscription(String, '/map/sessions', lambda m: got.update(sessions=json.loads(m.data)), LATCHED)
    end = time.monotonic() + 15.0
    while len(got) < 2 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'map' not in got:
        sys.exit('FAIL: no /map within 15 s: is mapping running?')
    sessions = got.get('sessions', {'single': True})
    if sessions.get('separate'):
        sys.exit('FAIL: the robot is on a part that is not joined to the map yet. Drive it to a place it '
                 'has mapped before, or save again once the app says "joined"')
    if sessions.get('pieces', 1) > 1:
        print(f'note: {sessions["pieces"] - 1} part(s) not joined to the map yet are not saved with it')
    m = got['map']
    raw = Layer(np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width), m.info.resolution,
                m.info.origin.position.x, m.info.origin.position.y)
    write_map(base, raw, without_furniture(raw))
    print(f'map:        ok  {base}.raw.npz, .pgm / .yaml (without furniture)')

    ok = True
    if sessions.get('single'):
        client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        ok = client.wait_for_service(timeout_sec=10.0)
        if ok:
            future = client.call_async(SerializePoseGraph.Request(filename=base))
            rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
            ok = future.result() is not None and future.result().result == SerializePoseGraph.Response.RESULT_SUCCESS
        print(f'pose graph: {"ok" if ok else "FAILED"}  {base}.posegraph / .data')
    else:
        for ending in ('.posegraph', '.data'):      # one saved earlier under this name is another map
            if os.path.exists(base + ending):
                os.remove(base + ending)
        print('pose graph: none (joined from several sessions): the robot uses the .raw.npz')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
