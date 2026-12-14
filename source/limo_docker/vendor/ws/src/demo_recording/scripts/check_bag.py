#!/usr/bin/env python3
"""Check a recorded demonstration (T11): every topic of the demonstration format present, color
>= 10 Hz, /odom >= 20 Hz, no gap > 0.5 s. Exit code 1 if anything fails.

  ros2 run demo_recording check_bag.py <bag folder> [<bag folder> ...]
"""
import sys
from collections import defaultdict

import rosbag2_py

from demo_recording.topics import problems


def read_stamps(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    stamps = defaultdict(list)
    while reader.has_next():
        topic, _data, t = reader.read_next()
        stamps[topic].append(t * 1e-9)
    return stamps


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    failed = 0
    for path in sys.argv[1:]:
        stamps = read_stamps(path)
        found = problems(stamps)
        duration = max((t[-1] for t in stamps.values() if t), default=0) - min((t[0] for t in stamps.values() if t), default=0)
        if found:
            failed += 1
            print(f'FAIL {path} ({duration:.1f} s)')
            for p in found:
                print(f'  - {p}')
        else:
            print(f'OK   {path} ({duration:.1f} s, ' + ', '.join(f'{k} {len(v)}' for k, v in sorted(stamps.items())) + ')')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
