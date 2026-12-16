"""Joining maps and noticing that the robot was carried away (numpy only, no ROS).

A Layer is an occupancy grid with its own origin. Transforms are (x, y, yaw): a point p of a layer is
at transform(p, x, y, yaw) in the map.

- JumpDetector: two scans shortly after each other, put together with the odometry, show the same
  room. When the robot is picked up and put down elsewhere they do not, whatever the odometry says.
- merge: a frozen map and the map being built, as one grid.
- match_cloud: where a piece of map (the walls and furniture around the robot) fits on another map,
  also when only a part of it overlaps. Walls connect at 90 degrees, so when both maps have a clear
  wall direction only the four headings that line the walls up are tried.
- write_map / read_map: <name>.raw.npz (everything, for localizing) and <name>.pgm + .yaml (the room
  without furniture, or any map made by Nav2's map_saver).
"""
import math
import os
import time
from dataclasses import dataclass

import numpy as np

from limo_mapping.relocalize_core import MapModel, global_search, local_search, subsample, transform
from limo_mapping.walls import OCC, find_segments, main_direction

IDENTITY = (0.0, 0.0, 0.0)
FAR = 1000.0        # m: the k-th map piece that is not joined yet lies k times this far off the map


@dataclass
class Layer:
    grid: np.ndarray        # int8 [row = y, col = x], -1 unknown, 0..100
    res: float
    ox: float
    oy: float

    def occupied(self):
        """Centres of the occupied cells (N x 2, m)."""
        rr, cc = np.nonzero(self.grid >= OCC)
        return np.stack([self.ox + (cc + 0.5) * self.res, self.oy + (rr + 0.5) * self.res], axis=1)


# -------------------------------------------------- transforms

def compose(a, b):
    """b first, then a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def invert(t):
    c, s = math.cos(t[2]), math.sin(t[2])
    return -c * t[0] - s * t[1], s * t[0] - c * t[1], -t[2]


def same_place(a, b, dist=0.3, ang=math.radians(8)):
    """Two poses that mean the same."""
    return math.dist(a[:2], b[:2]) <= dist and abs(math.remainder(a[2] - b[2], 2 * math.pi)) <= ang


def part_of(x):
    """Which piece a map x coordinate belongs to: 0 the map itself, k the k-th one not joined to it yet."""
    return max(0, int(math.floor(x / FAR + 0.5)))


def is_far(x):
    """A map x coordinate that belongs to a piece that is not joined yet."""
    return part_of(x) > 0


# -------------------------------------------------- carried away?

def overlap(points, ref, reach=0.15, per_m=0.04):
    """Share of points with a point of ref close by (both N x 2 in the same frame)."""
    if len(points) == 0 or len(ref) == 0:
        return 0.0
    pts = subsample(points, 130)
    d2 = ((pts[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2).min(axis=1)
    # far away the beams are wider apart
    size = np.maximum(reach, per_m * np.hypot(*(pts - pts.mean(axis=0)).T))
    return float((d2 <= size ** 2).mean())


class JumpDetector:
    """update() with every scan; returns the time of the last good scan once the robot has clearly
    been moved without the odometry noticing (`hold` s of scans that do not fit the ones before)."""

    def __init__(self, low=0.35, hold=1.0, refresh=0.5, min_points=30):
        self.low, self.hold, self.refresh, self.min_points = low, hold, refresh, min_points
        self.ref = None             # (points in the odometry frame, time)
        self.bad_since = None
        self.good_since = None      # scans agree with each other since

    def update(self, points, odom, t):
        if len(points) < self.min_points:       # carried against a coat, or an open hall: no verdict
            return None
        here = transform(points, *odom)
        if self.ref is None:
            self.ref, self.good_since = (here, t), t
            return None
        if overlap(here, self.ref[0]) >= self.low:
            self.bad_since = None
            if t - self.ref[1] >= self.refresh:
                self.ref = (here, t)
            return None
        self.bad_since = t if self.bad_since is None else self.bad_since
        if t - self.bad_since < self.hold:
            return None
        before = self.ref[1]
        self.ref, self.bad_since, self.good_since = (here, t), None, t
        return before

    def settled(self, t, seconds=1.0):
        """The robot stands (or drives) on the floor again: scans have agreed for some time."""
        return self.good_since is not None and self.bad_since is None and t - self.good_since >= seconds


class FitCheck:
    """Does the LiDAR still see what the map shows where SLAM thinks the robot is?

    JumpDetector only notices a sudden change. A robot that is turned slowly by hand, or whose wheels
    slip, gets a wrong pose bit by bit, and SLAM then draws the room a second time, turned. So every
    scan is compared with the last map it did fit (trusted), not with the newest one: that may have
    the wrong scans in it already. Points where that map is unknown do not count: new ground. Unless the
    beam had to go through a wall to get there: such a point does not fit.

    A pose close by that fits clearly better (`better`) counts as a misfit as well, however well the
    current one still does: near is then that pose, where the difference to the map is smallest."""

    def __init__(self, good=0.5, low=0.3, checks=3, min_known=0.3, reach=6.0, better=0.15, keep=10.0):
        self.good, self.low, self.checks, self.min_known, self.reach = good, low, checks, min_known, reach
        self.better = better
        # s a fitting map stays the one scans are compared with. Taking the newest every second let a slow
        # turn draw itself into it bit by bit: the robot was 25 degrees off and still "fitted 86 %"
        self.keep = keep
        self.models = {}            # id of a Layer -> (Layer, MapModel), for the two in use
        self.reset()

    def reset(self):
        self.trusted, self.bad, self.near = None, 0, None
        self.trusted_at = -math.inf
        self.models.clear()

    def trust(self, live, now, at_once=False):
        """live becomes the map to compare with: at once (SLAM moved its map), else once keep s have passed."""
        if at_once or now - self.trusted_at >= self.keep:
            self.trusted, self.trusted_at = live, now

    def model(self, layer):
        if id(layer) not in self.models:
            self.models = {k: v for k, v in self.models.items() if v[0] is self.trusted}
            self.models[id(layer)] = (layer, MapModel(layer.grid, layer.res, layer.ox, layer.oy, partial=True))
        return self.models[id(layer)][1]

    def fit(self, layer, points, pose):
        """Score (0-1) over the points where layer is known, or None when those are too few."""
        m, p = self.model(layer), transform(points, *pose)
        c = np.floor((p[:, 0] - m.ox) / m.res).astype(np.int64)
        r = np.floor((p[:, 1] - m.oy) / m.res).astype(np.int64)
        ok = (c >= 0) & (c < m.w) & (r >= 0) & (r < m.h)
        ok[ok] = m.known[r[ok], c[ok]]
        behind = int(self.through_wall(m, pose, p[~ok]).sum())
        if ok.sum() + behind < self.min_known * len(points):
            return None
        return float(m.close[r[ok], c[ok]].sum() / (ok.sum() + behind))

    @staticmethod
    def through_wall(m, pose, p, margin=0.3):
        """For each point p: does the beam from pose to it cross an occupied cell, more than margin before
        its end (closer is only a pose that is a little off)?"""
        dx, dy = p[:, 0] - pose[0], p[:, 1] - pose[1]
        far = np.maximum(np.hypot(dx, dy), 1e-6)
        d = np.arange(0.15, max(far.max(initial=0.0) - margin, 0.0), m.res / 2)
        c = np.floor((pose[0] + (dx / far)[:, None] * d - m.ox) / m.res).astype(np.int64)
        r = np.floor((pose[1] + (dy / far)[:, None] * d - m.oy) / m.res).astype(np.int64)
        on = (c >= 0) & (c < m.w) & (r >= 0) & (r < m.h) & (d < far[:, None] - margin)
        on[on] = m.grid[r[on], c[on]] >= OCC
        return on.any(axis=1)

    def closest(self, layer, points, pose):
        """The pose up to 0.6 m and 12 deg from this one where points fit layer best."""
        return local_search(self.model(layer), points, pose, xy=0.6, xy_step=0.1,
                            ang=math.radians(12), ang_step=math.radians(2))

    def map_moved(self, live, pose):
        """Did SLAM move its map (it closed a loop), so that the robot moved along with it? Not when
        the walls around the robot are still where they were: then only the robot's pose changed."""
        walls = subsample(cloud_around(self.trusted, pose, self.reach), 300)
        if len(walls) < 30:
            return True
        stayed = self.model(live).score(walls, pose)
        return stayed < self.good or self.closest(live, walls, pose).score - stayed >= self.better

    def update(self, live, points, pose, now=None):
        """(score or None: cannot tell, lost). live: SLAM's newest map; points: robot frame."""
        now = time.monotonic() if now is None else now
        self.near = None
        points = points[np.hypot(points[:, 0], points[:, 1]) <= self.reach]
        if live is None or len(points) < 30:
            return None, False
        if self.trusted is None:
            self.trust(live, now, at_once=True)
        score = self.fit(self.trusted, points, pose)
        if score is not None and score >= self.good:
            self.bad = 0
            self.trust(live, now)
            return score, False
        newest = self.fit(live, points, pose)
        fits_newest = newest is not None and newest >= self.good
        if score is None or (fits_newest and self.map_moved(live, pose)):
            self.bad = 0
            if fits_newest:
                self.trust(live, now, at_once=True)
            return newest, False
        near = self.closest(self.trusted, points, pose)
        if near.score >= self.good and near.score - score >= self.better:
            self.near = near
        elif score >= self.low:             # people, moved chairs: no other place fits better
            self.bad = 0
            if fits_newest:
                self.trust(live, now)
            return score, False
        self.bad += 1
        return score, self.bad >= self.checks


# -------------------------------------------------- one map from two

def moved(layer, t):
    """layer shifted by t (no rotation): the cells stay as they are."""
    return Layer(layer.grid, layer.res, layer.ox + t[0], layer.oy + t[1])


def merge(base, live, t):
    """base (in the map) with live (at t in the map) over it: what live knows wins, it is newer. The
    cells of base are never resampled, so merging again and again does not blur it."""
    res, (h, w) = base.res, live.grid.shape
    corners = np.array([[live.ox, live.oy], [live.ox + w * live.res, live.oy],
                        [live.ox, live.oy + h * live.res], [live.ox + w * live.res, live.oy + h * live.res]])
    corners = transform(corners, *t)
    bh, bw = base.grid.shape
    c0 = min(0, math.floor((corners[:, 0].min() - base.ox) / res))
    r0 = min(0, math.floor((corners[:, 1].min() - base.oy) / res))
    c1 = max(bw, math.ceil((corners[:, 0].max() - base.ox) / res))
    r1 = max(bh, math.ceil((corners[:, 1].max() - base.oy) / res))
    out = np.full((r1 - r0, c1 - c0), -1, dtype=np.int8)
    out[-r0:-r0 + bh, -c0:-c0 + bw] = base.grid
    ox, oy = base.ox + c0 * res, base.oy + r0 * res

    cc, rr = np.meshgrid(np.arange(out.shape[1]), np.arange(out.shape[0]))
    centres = np.stack([ox + (cc.ravel() + 0.5) * res, oy + (rr.ravel() + 0.5) * res], axis=1)
    back = transform(centres, *invert(t))
    c = np.floor((back[:, 0] - live.ox) / live.res).astype(np.int64)
    r = np.floor((back[:, 1] - live.oy) / live.res).astype(np.int64)
    inside = (c >= 0) & (c < w) & (r >= 0) & (r < h)
    new = np.full(len(centres), -1, dtype=np.int8)
    new[inside] = live.grid[r[inside], c[inside]]
    flat = out.reshape(-1)
    flat[new >= 0] = new[new >= 0]
    return Layer(out, res, ox, oy)


# -------------------------------------------------- where does it fit?

def model_of(layer, partial=False):
    return MapModel(layer.grid, layer.res, layer.ox, layer.oy, partial=partial)


def wall_direction(points, res=0.05, min_length=2.0):
    """Main wall direction (mod 90 deg), or None with less than min_length m of straight wall."""
    segs = [s for s, _ in find_segments(points, res, min_len=0.5)]
    return main_direction(segs) if sum(s.length for s in segs) >= min_length else None


def square_headings(of_map, of_cloud, spread=4, step=2):
    """Headings (rad) that line the cloud's walls up with the map's, +- spread deg."""
    if of_map is None or of_cloud is None:
        return None
    return np.array([of_map - of_cloud + k * math.pi / 2 + math.radians(d)
                     for k in range(4) for d in range(-spread, spread + 1, step)])


def match_cloud(model, direction, cloud, points=600):
    """Best and second best place of a robot on the map, given the cloud around it (robot frame)."""
    cloud = np.asarray(cloud, dtype=float)
    headings = square_headings(direction, wall_direction(cloud) if direction is not None else None)
    return global_search(model, subsample(cloud, points), angles=headings)


def cloud_around(layer, pose, reach=5.0):
    """The occupied cells within reach m of pose (both in the layer's frame), in the robot frame."""
    pts = layer.occupied()
    if len(pts) == 0:
        return pts
    pts = pts[np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1]) <= reach]
    return transform(pts, *invert(pose))


def match_layers(a, b, good=0.5, spots=10):
    """Where map b lies on map a: (transform, score), or (None, best score) when they do not clearly
    overlap. The robot could have stood anywhere on b, so several free spots of b are tried and the
    transform that fits all of b best wins."""
    model = model_of(a, partial=True)
    direction = wall_direction(a.occupied(), a.res)
    free = model_of(b).candidates(step=0.5, clearance=0.3)
    everything = subsample(b.occupied(), 1500)
    if len(free) == 0 or len(everything) < 40:
        return None, 0.0
    found = []
    for x, y in subsample(free, spots):
        cloud = cloud_around(b, (x, y, 0.0))
        if len(cloud) < 40:
            continue
        best, _ = match_cloud(model, direction, cloud)
        if best is None:
            continue
        t = compose((best.x, best.y, best.yaw), invert((x, y, 0.0)))
        fine = local_search(model, everything, t)
        found.append((fine.score, (fine.x, fine.y, fine.yaw)))
    if not found:
        return None, 0.0
    found.sort(key=lambda f: -f[0])
    score, t = found[0]
    # a different way to put b on a that fits about as well: not clear enough to join
    for s, other in found[1:]:
        turned = abs(math.remainder(other[2] - t[2], 2 * math.pi))
        if score - s < 0.05 and (math.dist(other[:2], t[:2]) > 0.5 or turned > math.radians(20)):
            return None, score
    return (t, score) if score >= good else (None, score)


# -------------------------------------------------- files

def write_map(path, raw, clean):
    """<path>.raw.npz and the picture <path>.pgm + <path>.yaml."""
    np.savez_compressed(path + '.raw.npz', grid=raw.grid.astype(np.int8), geometry=[raw.res, raw.ox, raw.oy])
    g = clean.grid
    picture = np.full(g.shape, 205, dtype=np.uint8)
    picture[(g >= 0) & (g < OCC)] = 254
    picture[g >= OCC] = 0
    with open(path + '.pgm', 'wb') as f:
        f.write(f'P5\n{g.shape[1]} {g.shape[0]}\n255\n'.encode())
        f.write(np.flipud(picture).tobytes())
    with open(path + '.yaml', 'w', encoding='utf-8') as f:
        f.write(f'image: {os.path.basename(path)}.pgm\nmode: trinary\nresolution: {clean.res}\n'
                f'origin: [{clean.ox}, {clean.oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def read_map(path):
    """The Layer saved at path (without extension): .raw.npz, or .pgm + .yaml without it."""
    if os.path.isfile(path + '.raw.npz'):
        with np.load(path + '.raw.npz') as d:
            res, ox, oy = (float(v) for v in d['geometry'])
            return Layer(d['grid'].astype(np.int8), res, ox, oy)
    import yaml
    with open(path + '.yaml', encoding='utf-8') as f:
        info = yaml.safe_load(f)
    with open(path + '.pgm', 'rb') as f:
        data = f.read()
    fields, at = [], 0
    while len(fields) < 4:                      # P5, width, height, maxval; comments start with #
        end = at
        while data[end:end + 1] not in (b' ', b'\n', b'\r', b'\t'):
            end += 1
        if data[at:at + 1] == b'#':
            at = data.index(b'\n', at) + 1
            continue
        if end > at:
            fields.append(data[at:end])
        at = end + 1
    w, h = int(fields[1]), int(fields[2])
    picture = np.flipud(np.frombuffer(data[at:at + w * h], dtype=np.uint8).reshape(h, w))
    grid = np.full((h, w), -1, dtype=np.int8)
    grid[picture >= 250] = 0
    grid[picture <= 89] = 100                   # (255 - v) / 255 >= 0.65
    return Layer(grid, float(info['resolution']), float(info['origin'][0]), float(info['origin'][1]))
