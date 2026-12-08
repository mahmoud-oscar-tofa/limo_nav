"""Run one search from the command line, for testing T7:

  ros2 run target_search search_once bottle --points <file.yaml>
"""
import argparse
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_simple_commander.robot_navigator import BasicNavigator

from target_search.search import TargetSearch, load_points


def main():
    default = os.path.join(get_package_share_directory('target_search'), 'config', 'search_points_small_house.yaml')
    parser = argparse.ArgumentParser()
    parser.add_argument('target_class')
    parser.add_argument('--points', default=default)
    parser.add_argument('--start', type=int, default=0)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    nav = BasicNavigator('search_once')
    nav.get_logger().info('waiting for Nav2')
    nav.nav_to_pose_client.wait_for_server()
    search = TargetSearch(nav, load_points(args.points))
    t0 = time.monotonic()
    result, index = search.run(args.target_class, args.start)
    print(f'RESULT {result} at point {index + 1} after {time.monotonic() - t0:.0f} s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
