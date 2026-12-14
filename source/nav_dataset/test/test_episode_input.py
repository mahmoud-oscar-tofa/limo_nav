"""build_dataset reads an episode folder of demo_recording's collect.py like a bag."""
import csv
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import build_dataset  # noqa: E402

cv2 = pytest.importorskip('cv2')


def write_episode(d):
    os.makedirs(os.path.join(d, 'frames'))
    with open(os.path.join(d, 'odom.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw', 'map_x', 'map_y', 'map_yaw', 'v', 'w'])
        for k in range(101):                                   # 5 s at 20 Hz, 0.2 m/s straight ahead
            t = k * 0.05
            w.writerow([t, min(0.2 * t, 0.8), 0.0, 0.0, '', '', '', 0.2, 0.0])
    ok, jpg = cv2.imencode('.jpg', np.zeros((48, 64, 3), np.uint8))
    with open(os.path.join(d, 'frames.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'file', 'box_cx', 'box_cy', 'box_score'])
        for k in range(17):                                     # 4 fps, 0 .. 4 s (stops at 4 s)
            name = f'{k:05d}.jpg'
            with open(os.path.join(d, 'frames', name), 'wb') as img:
                img.write(jpg.tobytes())
            w.writerow([k * 0.25, name, 32.0, 24.0, 0.9] if k % 2 else [k * 0.25, name, '', '', ''])


def test_episode_folder_becomes_samples(tmp_path):
    ep = str(tmp_path / 'ep')
    write_episode(ep)
    times, poses, images, boxes = build_dataset.read_episode(ep)
    assert len(times) == 101 and len(images) == 17 and boxes[1][1] == (32.0, 24.0) and boxes[0][1] is None
    a = SimpleNamespace(fps=4.0, dt=0.1, horizon=10, stop_dist=0.05, camera=(387.0, 387.0, 320.0, 240.0),
                        camera_pose=(0.17, 0.0, 0.19, 0.0))
    row = {'traj_id': 'ep', 'target_class': 'chair', 'instruction': 'Go to the chair in front and stop.',
           'bag_path': ep}
    samples, err = build_dataset.build_trajectory(row, a, None, str(tmp_path / 'out'))
    assert err is None and len(samples) >= 10
    first = samples[0]
    assert first['waypoints'][-1][0] == pytest.approx(0.2, abs=0.02)   # 1 s ahead at 0.2 m/s
    assert samples[-1]['stop']                                         # stood still at the end
