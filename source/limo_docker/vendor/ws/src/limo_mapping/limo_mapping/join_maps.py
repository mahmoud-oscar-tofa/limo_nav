"""Join two saved maps that overlap (two rooms, two halves of a hall) into a new one.

  ros2 run limo_mapping join_maps room_a room_b both --dir /data/maps

room_b is laid on room_a: the walls connect at 90 degrees, so it is tried in the four headings that
line them up (all around when a map has no clear wall direction). The objects of both maps come
along. The two maps need a part in common of a few metres with some corners or furniture in it.
"""
import argparse
import math
import os
import shutil
import sys

import numpy as np
import yaml

from limo_mapping.relocalize_core import transform
from limo_mapping.save_map import without_furniture
from limo_mapping.sessions_core import match_layers, merge, read_map, write_map


def read_objects(path):
    try:
        with open(path + '.objects.yaml', encoding='utf-8') as f:
            return (yaml.safe_load(f) or {}).get('objects') or []
    except FileNotFoundError:
        return []


def join_objects(a, b, t, same=0.6):
    """a, and those of b (moved by t) that a does not have at that place yet, with ids of their own."""
    out = [dict(o) for o in a]
    count = {}
    for o in out:
        tail = str(o['id']).rsplit('_', 1)[-1]
        count[o['class']] = max(count.get(o['class'], 0), int(tail) if tail.isdigit() else 0)
    for o in b:
        x, y = transform(np.array([[float(o['x']), float(o['y'])]]), *t)[0]
        if any(k['class'] == o['class'] and math.dist((k['x'], k['y']), (x, y)) <= same for k in a):
            continue
        n = count[o['class']] = count.get(o['class'], 0) + 1
        out.append({**o, 'id': f'{o["class"]}_{n}', 'x': round(float(x), 3), 'y': round(float(y), 3)})
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('a')
    parser.add_argument('b')
    parser.add_argument('out')
    parser.add_argument('--dir', default='.')
    args = parser.parse_args()
    if args.out in ('new', args.a, args.b):
        sys.exit('FAIL: give the joined map a name of its own (not "new")')
    path = lambda name: os.path.join(os.path.expanduser(args.dir), name)   # noqa: E731
    try:
        a, b = read_map(path(args.a)), read_map(path(args.b))
    except FileNotFoundError as e:
        sys.exit(f'FAIL: no such map: {e.filename}')
    t, score = match_layers(a, b)
    if t is None:
        sys.exit(f'FAIL: {args.a} and {args.b} do not clearly overlap (best {score:.2f}): map a part that is on both')
    raw = merge(a, b, t)
    write_map(path(args.out), raw, without_furniture(raw))
    for ending in ('.posegraph', '.data'):
        if os.path.exists(path(args.out) + ending):
            os.remove(path(args.out) + ending)
    objects = join_objects(read_objects(path(args.a)), read_objects(path(args.b)), t)
    with open(path(args.out) + '.objects.yaml', 'w', encoding='utf-8') as f:
        yaml.safe_dump({'frame_id': 'map', 'objects': objects}, f, sort_keys=False)
    for name in (args.a, args.b):           # the pictures of the objects
        if os.path.isdir(path(name) + '.photos'):
            shutil.copytree(path(name) + '.photos', path(args.out) + '.photos', dirs_exist_ok=True)
    print(f'PASS: {args.b} lies at ({t[0]:.2f}, {t[1]:.2f}), {math.degrees(t[2]):.0f} deg on {args.a} '
          f'(fits {score:.2f}); saved as {args.out} with {len(objects)} objects')


if __name__ == '__main__':
    main()
