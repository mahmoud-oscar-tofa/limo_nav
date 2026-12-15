"""Save the object map (/objects) next to a saved map, so it is known again when localizing on it. The
pictures of the objects go to <map>.photos/.

  ros2 run object_localization save_objects /data/maps/test_area.objects.yaml
"""
import os
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection3DArray

from object_detection.color import of_detection
from object_localization.core import PHOTO, photo_folder
from object_localization.node import LATCHED, PHOTOS


def to_dicts(msg):
    out = []
    for d in msg.detections:
        h = max(d.results, key=lambda r: r.hypothesis.score, default=None)
        c = d.bbox.center.position
        out.append({'id': d.id, 'class': h.hypothesis.class_id if h else d.id, 'score': round(h.hypothesis.score, 3) if h else None,
                    'color': of_detection(d),
                    'photo': next((r.hypothesis.class_id[len(PHOTO):] for r in d.results
                                   if r.hypothesis.class_id.startswith(PHOTO)), ''),
                    'pinned': any(r.hypothesis.class_id == 'pinned' for r in d.results),
                    'x': round(c.x, 3), 'y': round(c.y, 3), 'z': round(c.z, 3), 'size': round(d.bbox.size.x, 3)})
    return out


def save_photos(folder, keys, photos):
    """The pictures with these keys, and no others (the map may have been saved before)."""
    os.makedirs(folder, exist_ok=True)
    for name in os.listdir(folder):
        if name.endswith('.jpg') and name[:-4] not in keys:
            os.remove(os.path.join(folder, name))
    for key in keys & photos.keys():
        with open(os.path.join(folder, f'{key}.jpg'), 'wb') as f:
            f.write(photos[key])


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        raise SystemExit('usage: save_objects <file.yaml>')
    rclpy.init()
    node = Node('save_objects')
    got, photos = [], {}
    node.create_subscription(Detection3DArray, '/objects', got.append, LATCHED)
    node.create_subscription(CompressedImage, '/objects/photos',
                             lambda m: photos.update({m.header.frame_id: bytes(m.data)}), PHOTOS)
    end = time.monotonic() + 5.0
    objects, keys = [], set()
    while (not got or keys - photos.keys()) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        objects = to_dicts(got[-1]) if got else []
        keys = {o['photo'] for o in objects if o['photo']}
    os.makedirs(os.path.dirname(os.path.abspath(args[0])), exist_ok=True)
    with open(args[0], 'w', encoding='utf-8') as f:
        yaml.safe_dump({'frame_id': 'map', 'objects': objects}, f, sort_keys=False)
    save_photos(photo_folder(args[0]), keys, photos)
    print(f'{len(objects)} objects saved to {args[0]}' + ('' if got else ' (object_localization is not running)'))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
