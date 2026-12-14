"""Demonstration bags -> LightNav-0 fine-tuning dataset (O8).

  python build_dataset.py --index material/demonstrations/index.csv --out <dir> \
      --action-tokenizer <LightNav-0 checkpoint>/action_tokenizer

Reads every successful episode of index.csv: a bag of T11's record_demo.py, or a folder of
demo_recording's collect.py (frames and positions saved while the robot heads for the object, started
from the app). Samples it at 4 fps and writes:
  <out>/frames/<traj_id>/<i>.jpg   the camera frames of the episode (original size: the training
                                   script resizes them with LightNav-0's own preprocessing)
  <out>/train.jsonl, val.jsonl, test.jsonl   one sample per frame (labels.py says what is in it)
  <out>/stats.md                   trajectories, samples, objects per split, RVQ round-trip error

Splits are by trajectory (70 / 15 / 15, --seed). Needs: numpy, opencv-python, rosbags (reads the
rosbag2 mcap bags without ROS).
"""
import argparse
import csv
import json
import os
from collections import Counter, defaultdict

import numpy as np

import labels

IMAGE = '/camera/color/image_raw/compressed'


def yaw_of(q):
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def read_bag(path, target):
    """odom (times, poses), images [(t, jpeg bytes)] and target boxes {t: (cx, cy)} of a bag."""
    from rosbags.highlevel import AnyReader
    from pathlib import Path

    odom_t, odom_p, images, boxes = [], [], [], []
    with AnyReader([Path(path)]) as reader:
        wanted = [c for c in reader.connections if c.topic in ('/odom', IMAGE, '/detections')]
        for conn, _, raw in reader.messages(connections=wanted):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == '/odom':
                p = msg.pose.pose
                odom_t.append(stamp(msg.header))
                odom_p.append((p.position.x, p.position.y, yaw_of(p.orientation)))
            elif conn.topic == IMAGE:
                images.append((stamp(msg.header), bytes(msg.data)))
            else:
                best = None
                for d in msg.detections:
                    for r in d.results:
                        if r.hypothesis.class_id == target and (best is None or r.hypothesis.score > best[0]):
                            best = (r.hypothesis.score, d.bbox.center.position.x, d.bbox.center.position.y)
                boxes.append((stamp(msg.header), None if best is None else best[1:]))
    order = np.argsort(odom_t)
    return (np.asarray(odom_t)[order], np.asarray(odom_p)[order], sorted(images, key=lambda x: x[0]),
            sorted(boxes, key=lambda x: x[0]))


def read_episode(path):
    """The same as read_bag, from an episode folder of demo_recording's collect.py (odom.csv,
    frames.csv, frames/*.jpg): the frames there are only those taken while heading for the object."""
    odom_t, odom_p, images, boxes = [], [], [], []
    with open(os.path.join(path, 'odom.csv'), newline='') as f:
        for r in csv.DictReader(f):
            odom_t.append(float(r['t']))
            odom_p.append((float(r['x']), float(r['y']), float(r['yaw'])))
    with open(os.path.join(path, 'frames.csv'), newline='') as f:
        for r in csv.DictReader(f):
            t = float(r['t'])
            with open(os.path.join(path, 'frames', r['file']), 'rb') as img:
                images.append((t, img.read()))
            boxes.append((t, (float(r['box_cx']), float(r['box_cy'])) if r['box_cx'] else None))
    order = np.argsort(odom_t)
    return np.asarray(odom_t)[order], np.asarray(odom_p)[order], sorted(images, key=lambda x: x[0]), boxes


def nearest(items, t, max_gap):
    """The item (t, value) closest to t within max_gap s, else None."""
    if not items:
        return None
    ts = [x[0] for x in items]
    i = int(np.searchsorted(ts, t))
    best = min((j for j in (i - 1, i) if 0 <= j < len(items)), key=lambda j: abs(ts[j] - t))
    return items[best] if abs(ts[best] - t) <= max_gap else None


def load_bundle(path):
    """Codebooks, weights, horizon and representation of LightNav-0's RVQ action tokenizer."""
    with open(os.path.join(path, 'manifest.json')) as f:
        man = json.load(f)
    cbs = [np.load(os.path.join(path, fn)).astype(np.float32) for fn in man['codebook_files']]
    w = np.load(os.path.join(path, man['jacobian_weights_file'])).astype(np.float32)
    return cbs, w, int(man['horizon']), man['representation']


def build_trajectory(row, a, bundle, out):
    import cv2

    tid, target = row['traj_id'], row['target_class']
    path = row['bag_path']
    if os.path.isfile(os.path.join(path, 'odom.csv')):          # collect.py's episode folder
        times, poses, images, boxes = read_episode(path)
    else:
        times, poses, images, boxes = read_bag(path, target)
    if len(times) < 2 or not images:
        return [], 'no odom or no images'
    frames_dir = os.path.join(out, 'frames', tid)
    os.makedirs(frames_dir, exist_ok=True)
    horizon = bundle[2] if bundle else a.horizon
    samples, size = [], None
    for i, t in enumerate(labels.sample_times(max(images[0][0], times[0]), min(images[-1][0], times[-1]), a.fps)):
        img = nearest(images, t, 0.5 / a.fps)
        wps = labels.waypoints(times, poses, t, horizon, a.dt)
        if img is None or wps is None:
            continue
        frame = cv2.imdecode(np.frombuffer(img[1], np.uint8), cv2.IMREAD_COLOR)
        size = (frame.shape[1], frame.shape[0])
        path = os.path.join(frames_dir, f'{len(samples):05d}.jpg')
        cv2.imwrite(path, frame)
        stop = labels.is_stop(times, poses, t, a.stop_dist)
        box = nearest(boxes, t, 0.3)
        box = box[1] if box else None
        apos = labels.apos_id(wps, stop, a.camera, a.camera_pose, size)
        opos = labels.opos_id(box, size)
        sample = {'traj_id': tid, 'frame': len(samples), 'time': round(t - times[0], 3),
                  'frames_dir': os.path.relpath(frames_dir, out), 'instruction': row['instruction'],
                  'target_class': target, 'waypoints': np.round(wps, 4).tolist(), 'stop': stop,
                  'apos': apos, 'opos': opos, 'target_px': box}
        if bundle:
            cbs, w, h, rep = bundle
            codes = labels.rvq_encode(cbs, w, wps, rep)
            err = float(np.max(np.linalg.norm(labels.rvq_decode(cbs, w, codes, h, rep)[:, :2] - wps[:, :2], axis=1)))
            sample.update(codes=codes, rvq_error=round(err, 4), answer=labels.answer(apos, opos, codes))
        samples.append(sample)
    return samples, None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--index', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--action-tokenizer', help="the checkpoint's action_tokenizer/ (manifest.json): adds codes and answer")
    p.add_argument('--fps', type=float, default=4.0)
    p.add_argument('--dt', type=float, default=0.1, help='s between waypoints')
    p.add_argument('--horizon', type=int, default=10, help='waypoints (without an action tokenizer)')
    p.add_argument('--stop-dist', type=float, default=0.05)
    p.add_argument('--camera', type=lambda s: tuple(map(float, s.split(','))), default=(387.0, 387.0, 320.0, 240.0),
                   help='fx,fy,cx,cy of the colour camera (camera_info k[0],k[4],k[2],k[5])')
    p.add_argument('--camera-pose', type=lambda s: tuple(map(float, s.split(','))), default=(0.17, 0.0, 0.19, 0.0),
                   help='x,y,z,yaw of the camera in base_link (limo_docker CAMERA_POSE)')
    p.add_argument('--seed', type=int, default=0)
    a = p.parse_args()

    bundle = load_bundle(a.action_tokenizer) if a.action_tokenizer else None
    with open(a.index, newline='') as f:
        rows = [r for r in csv.DictReader(f) if r.get('success', '0').strip() == '1']
    base = os.path.dirname(os.path.abspath(a.index))
    for r in rows:
        if not os.path.isabs(r['bag_path']):
            r['bag_path'] = os.path.join(base, r['bag_path'])
    os.makedirs(a.out, exist_ok=True)
    splits = labels.split([r['traj_id'] for r in rows], a.seed)
    per_split, skipped, errors = defaultdict(list), [], []
    for r in rows:
        samples, why = build_trajectory(r, a, bundle, a.out)
        if why:
            skipped.append((r['traj_id'], why))
            continue
        per_split[splits[r['traj_id']]].extend(samples)
        errors += [s['rvq_error'] for s in samples if 'rvq_error' in s]
        print(f"{r['traj_id']}: {len(samples)} samples -> {splits[r['traj_id']]}")
    for name in ('train', 'val', 'test'):
        with open(os.path.join(a.out, f'{name}.jsonl'), 'w') as f:
            for s in per_split[name]:
                f.write(json.dumps(s) + '\n')
    write_stats(a.out, per_split, skipped, errors)


def write_stats(out, per_split, skipped, errors):
    lines = ['# Dataset statistics', '', '| Split | Trajectories | Samples | Stop samples | Target visible | Objects |',
             '| --- | --- | --- | --- | --- | --- |']
    for name in ('train', 'val', 'test'):
        s = per_split[name]
        objects = Counter(c for _, c in {(x['traj_id'], x['target_class']) for x in s})   # trajectories per class
        lines.append(f"| {name} | {len({x['traj_id'] for x in s})} | {len(s)} | {sum(x['stop'] for x in s)} | "
                     f"{sum(x['opos'] > 0 for x in s)} | {', '.join(f'{k} {v}' for k, v in sorted(objects.items()))} |")
    if errors:
        e = np.asarray(errors)
        lines += ['', f'RVQ round trip (max waypoint error per sample): mean {e.mean() * 100:.1f} cm, '
                  f'max {e.max() * 100:.1f} cm, {int((e > 0.05).sum())} samples over 5 cm']
    if skipped:
        lines += ['', 'Skipped: ' + ', '.join(f'{t} ({w})' for t, w in skipped)]
    with open(os.path.join(out, 'stats.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
