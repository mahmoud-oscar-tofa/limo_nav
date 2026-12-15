"""Save the object map (/objects) next to a saved map, so it is known again when localizing on it.

  ros2 run object_localization save_objects /data/maps/test_area.objects.yaml
"""
import os
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray

from object_detection.color import of_detection
from object_localization.node import LATCHED


def to_dicts(msg):
    out = []
    for d in msg.detections:
        h = max(d.results, key=lambda r: r.hypothesis.score, default=None)
        c = d.bbox.center.position
        out.append({'id': d.id, 'class': h.hypothesis.class_id if h else d.id, 'score': round(h.hypothesis.score, 3) if h else None,
                    'color': of_detection(d), 'pinned': any(r.hypothesis.class_id == 'pinned' for r in d.results),
                    'x': round(c.x, 3), 'y': round(c.y, 3), 'z': round(c.z, 3), 'size': round(d.bbox.size.x, 3)})
    return out


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        raise SystemExit('usage: save_objects <file.yaml>')
    rclpy.init()
    node = Node('save_objects')
    got = []
    node.create_subscription(Detection3DArray, '/objects', got.append, LATCHED)
    end = time.monotonic() + 5.0
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    objects = to_dicts(got[-1]) if got else []
    os.makedirs(os.path.dirname(os.path.abspath(args[0])), exist_ok=True)
    with open(args[0], 'w', encoding='utf-8') as f:
        yaml.safe_dump({'frame_id': 'map', 'objects': objects}, f, sort_keys=False)
    print(f'{len(objects)} objects saved to {args[0]}' + ('' if got else ' (object_localization is not running)'))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
