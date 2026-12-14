"""Spin a node until the job stops, then clean up without a traceback.

A stopped job's node gets SIGINT twice: from ros2 launch and from the connector's job runner (it
signals the whole process group). The second one arrived inside destroy_node() and printed a
KeyboardInterrupt traceback. During cleanup SIGINT is ignored; SIGTERM still ends the process.
"""
import signal

import rclpy
from rclpy.executors import ExternalShutdownException


def spin(node, on_exit=None):
    """rclpy.spin(node) until Ctrl-C / launch shutdown; on_exit() runs before the node is destroyed
    (while ROS is still up, e.g. to publish a last message)."""
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if on_exit is not None and rclpy.ok():
            on_exit()
        node.destroy_node()
        rclpy.try_shutdown()
