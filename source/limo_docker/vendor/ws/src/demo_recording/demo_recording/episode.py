"""One recorded approach as a folder (no ROS here, so it can be tested).

  <out>/<traj_id>/
    frames/00000.jpg ...   camera frames (the camera's own JPEG, not re-encoded)
    frames.csv             t, file, box_cx, box_cy, box_score: the target's best detection box (pixels)
                           within 0.3 s of the frame, empty when not seen; map_x, map_y, map_yaw: where
                           the robot was (empty without a map)
    odom.csv               t, x, y, yaw (odom frame), map_x, map_y, map_yaw (empty without a map), v, w
                           at the odometry rate, so the dataset builder has the future waypoints
    meta.json              instruction, target, mode, start pose, target object, result, counts
  <out>/index.csv          one row per episode (demo_recording.topics.INDEX_COLUMNS); bag_path is
                           the folder. nav_dataset/build_dataset.py reads these like the bags.

Frames are saved only while the robot heads for the object (should_record), `rate` per second (the camera's
frame closest after each 1/rate s); poses are saved for the whole episode.
"""
import csv
import json
import math
import os

from demo_recording.topics import INDEX_COLUMNS

# mission states in which the robot drives toward the target (mission_control): goto drives (DRIVE),
# find guides the user to it (GUIDE), both end with the approach (APPROACH)
TOWARD = ('DRIVE', 'GUIDE', 'APPROACH')


def should_record(mode, state, moving):
    """Save frames now? mission: while the mission heads for the object; manual: while moving."""
    if mode == 'mission':
        return state in TOWARD
    return moving


def moving(v, w, min_v=0.02, min_w=0.05):
    return abs(v) >= min_v or abs(w) >= min_w


class Episode:
    def __init__(self, out, traj_id, meta, rate=4.0):
        self.out, self.traj_id = out, traj_id
        self.dir = os.path.join(out, traj_id)
        if os.path.exists(self.dir):
            raise FileExistsError(self.dir)
        os.makedirs(os.path.join(self.dir, 'frames'))
        self.meta = dict(meta, traj_id=traj_id)
        self.period = 1.0 / rate if rate > 0 else 0.0
        self.due = None             # when the next frame is wanted
        self.map_pose = ['', '', '']
        self.frames = 0
        self.poses = 0
        self._frames = open(os.path.join(self.dir, 'frames.csv'), 'w', newline='', encoding='utf-8')
        self._odom = open(os.path.join(self.dir, 'odom.csv'), 'w', newline='', encoding='utf-8')
        self.fw, self.ow = csv.writer(self._frames), csv.writer(self._odom)
        self.fw.writerow(['t', 'file', 'box_cx', 'box_cy', 'box_score', 'map_x', 'map_y', 'map_yaw'])
        self.ow.writerow(['t', 'x', 'y', 'yaw', 'map_x', 'map_y', 'map_yaw', 'v', 'w'])

    def pose(self, t, odom, map_pose, v, w):
        """odom: (x, y, yaw); map_pose: (x, y, yaw) or None."""
        self.map_pose = [f'{c:.4f}' for c in map_pose] if map_pose else ['', '', '']
        self.ow.writerow([f'{t:.4f}', *(f'{c:.4f}' for c in odom), *self.map_pose, f'{v:.3f}', f'{w:.3f}'])
        self.poses += 1

    def frame(self, t, jpeg, box=None):
        """Save a frame when one is due. box: (cx, cy, score) or None. Returns whether it was saved."""
        if self.due is not None and t < self.due - 1e-6:
            return False
        # counted from when it was due, not from when it came: otherwise 30 Hz pictures give 3.75 per
        # second instead of 4. After a pause it starts anew
        late = self.due is None or t - self.due >= self.period
        self.due = (t if late else self.due) + self.period
        name = f'{self.frames:05d}.jpg'
        with open(os.path.join(self.dir, 'frames', name), 'wb') as f:
            f.write(jpeg)
        b = [f'{box[0]:.1f}', f'{box[1]:.1f}', f'{box[2]:.3f}'] if box else ['', '', '']
        self.fw.writerow([f'{t:.4f}', name, *b, *self.map_pose])
        self.frames += 1
        return True

    def finish(self, result, success, index='index.csv'):
        """Close the files, write meta.json and append the episode to <out>/index.csv."""
        self._frames.close()
        self._odom.close()
        self.meta.update(result=result, success=bool(success), frames=self.frames, poses=self.poses)
        with open(os.path.join(self.dir, 'meta.json'), 'w', encoding='utf-8') as f:
            json.dump(self.meta, f, indent=2)
        path = os.path.join(self.out, index)
        new = not os.path.exists(path)
        start = self.meta.get('start') or [math.nan] * 3
        with open(path, 'a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if new:
                w.writerow(INDEX_COLUMNS)
            w.writerow([self.traj_id, self.meta.get('instruction', ''), self.meta.get('target', ''),
                        *(f'{c:.3f}' for c in start), 1 if success else 0, self.dir])
        return path
