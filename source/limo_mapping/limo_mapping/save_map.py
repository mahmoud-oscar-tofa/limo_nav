"""Save the map slam_toolbox is building, in both forms T4 needs:

- <name>.pgm + <name>.yaml: the image, for Nav2's map server and for looking at
- <name>.posegraph + <name>.data: the pose graph, for localization.launch.py

  ros2 run limo_mapping save_map test_area --dir ~/maps
"""
import argparse
import os
import subprocess
import sys

import rclpy
from slam_toolbox.srv import SerializePoseGraph


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('name')
    parser.add_argument('--dir', default='.', help='output folder')
    parser.add_argument('--use-sim-time', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    base = os.path.join(os.path.abspath(os.path.expanduser(args.dir)), args.name)
    os.makedirs(os.path.dirname(base), exist_ok=True)

    # map_saver waits 2 s for /map by default: too short for a big map (a whole house is a few hundred
    # kB over UDP) right after the node starts. 10 s, and once more if it still missed it.
    for _ in range(2):
        image = subprocess.run(
            ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
             '--ros-args', '-p', f'use_sim_time:={str(args.use_sim_time).lower()}', '-p', 'save_map_timeout:=10.0'],
            check=False)
        if image.returncode == 0:
            break

    rclpy.init()
    node = rclpy.create_node('save_map')
    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    ok = client.wait_for_service(timeout_sec=10.0)
    if ok:
        future = client.call_async(SerializePoseGraph.Request(filename=base))
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        ok = future.result() is not None and future.result().result == SerializePoseGraph.Response.RESULT_SUCCESS
    node.destroy_node()
    rclpy.shutdown()

    print(f'image:      {"ok" if image.returncode == 0 else "FAILED"}  {base}.pgm / .yaml')
    print(f'pose graph: {"ok" if ok else "FAILED"}  {base}.posegraph / .data')
    sys.exit(0 if ok and image.returncode == 0 else 1)


if __name__ == '__main__':
    main()
