import csv
import json
import os

import pytest

from demo_recording.episode import Episode, moving, should_record


def test_frames_only_while_heading_for_the_object():
    assert should_record('mission', 'DRIVE', False)
    assert should_record('mission', 'APPROACH', False)
    assert not should_record('mission', 'SEARCH', True)        # searching is not toward the object
    assert not should_record('mission', 'RETURN', True)
    assert should_record('manual', None, moving(0.1, 0.0))
    assert not should_record('manual', None, moving(0.0, 0.01))


def test_episode_folder_and_index(tmp_path):
    ep = Episode(str(tmp_path), 'e1', {'instruction': 'Go to the chair in front and stop.', 'target': 'chair',
                                      'start': [1.0, 2.0, 0.5]}, rate=4.0)
    for k in range(20):                                         # 20 odometry poses at 20 Hz
        ep.pose(k * 0.05, (k * 0.01, 0.0, 0.0), (1.0 + k * 0.01, 2.0, 0.5), 0.2, 0.0)
    saved = [ep.frame(k * 0.1, b'\xff\xd8jpeg', (320.0, 240.0, 0.9) if k % 2 else None) for k in range(10)]
    assert [k for k in range(10) if saved[k]] == [0, 3, 5, 8]   # rate 4: due at 0, 0.25, 0.5 and 0.75 s
    index = ep.finish('ARRIVED', True)
    meta = json.load(open(os.path.join(ep.dir, 'meta.json')))
    assert meta['result'] == 'ARRIVED' and meta['frames'] == sum(saved) and meta['poses'] == 20
    with open(os.path.join(ep.dir, 'frames.csv')) as f:
        rows = list(csv.DictReader(f))
    assert float(rows[0]['map_x']) == 1.19                      # each frame with where the robot was
    assert len(rows) == sum(saved) and os.path.isfile(os.path.join(ep.dir, 'frames', rows[0]['file']))
    with open(index) as f:
        row = list(csv.DictReader(f))[0]
    assert row['traj_id'] == 'e1' and row['success'] == '1' and row['bag_path'] == ep.dir
    with pytest.raises(FileExistsError):
        Episode(str(tmp_path), 'e1', {})
