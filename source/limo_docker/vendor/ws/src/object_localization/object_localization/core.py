"""Object localization without ROS: box + depth -> 3D point, and the map of objects seen so far."""
import math
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np


PHOTO = 'photo:'        # an object's picture travels as a hypothesis "photo:<key>" with score 0


def photo_folder(objects_file):
    """Where the pictures of the objects in <map>.objects.yaml are: <map>.photos/<key>.jpg."""
    return objects_file.removesuffix('.yaml').removesuffix('.objects') + '.photos'


def view_quality(box, size, score):
    """How good a picture of the object this box would be (0-1): sure, large, and not cut off by the
    edge of the image (size: its width and height)."""
    (x1, y1, x2, y2), (w, h) = box, size
    large = min(1.0, (x2 - x1) * (y2 - y1) / (0.15 * w * h))
    cut = x1 < 4 or y1 < 4 or x2 > w - 4 or y2 > h - 4
    return score * large * (0.4 if cut else 1.0)


def photo_box(box, size, margin=0.15):
    """The part of the image to cut out (x1, y1, x2, y2 in whole pixels): the box and some room around it."""
    (x1, y1, x2, y2), (w, h) = box, size
    dx, dy = margin * (x2 - x1), margin * (y2 - y1)
    return max(0, int(x1 - dx)), max(0, int(y1 - dy)), min(w, math.ceil(x2 + dx)), min(h, math.ceil(y2 + dy))


def depth_in_m(msg_encoding, data):
    """Depth image as float metres: 16UC1 is millimetres (the Orbbec driver), 32FC1 metres (Gazebo)."""
    if msg_encoding in ('16UC1', 'mono16'):
        return data.astype(np.float32) / 1000.0
    return data.astype(np.float32)


def box_to_depth(box, color_k, depth_k):
    """(x1, y1, x2, y2) in colour pixels -> the same rays in depth pixels.

    The colour and depth cameras sit a few cm apart and can have other resolutions and fields of view;
    going through normalised image coordinates handles the second, and the inner-50 % window plus the
    median absorbs the few pixels of shift from the first.
    """
    fx, fy, cx, cy = color_k
    dfx, dfy, dcx, dcy = depth_k
    x1, y1, x2, y2 = box
    return ((x1 - cx) / fx * dfx + dcx, (y1 - cy) / fy * dfy + dcy,
            (x2 - cx) / fx * dfx + dcx, (y2 - cy) / fy * dfy + dcy)


def box_depth(depth, box, min_depth=0.3, max_depth=4.0, min_valid=0.2, share=0.15, bin_size=0.1):
    """Depth (m) of the object in the inner 50 % of the box; None when too few pixels are valid.

    Not the plain median: a chair's box also holds the table or wall seen between its legs and through
    its back, often more pixels than the chair itself. The object is the nearest surface that fills a
    real part of the window: the nearest 10 cm depth band holding at least `share` of the valid pixels
    (with its neighbours), and the median within that band.
    """
    h, w = depth.shape
    x1, y1, x2, y2 = box
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) / 4, (y2 - y1) / 4
    c0, c1 = max(0, int(cx - hw)), min(w, int(math.ceil(cx + hw)))
    r0, r1 = max(0, int(cy - hh)), min(h, int(math.ceil(cy + hh)))
    if c1 <= c0 or r1 <= r0:
        return None
    patch = depth[r0:r1, c0:c1].ravel()
    valid = patch[np.isfinite(patch) & (patch >= min_depth) & (patch <= max_depth)]
    if len(valid) < max(3, min_valid * len(patch)):
        return None
    return nearest_band(valid, min_depth, share, bin_size)


def mask_depth(depth, labels, index, color_k, depth_k, color_width, min_depth=0.3, max_depth=4.0,
               min_pixels=10, min_valid=0.2, share=0.15, bin_size=0.1):
    """(depth in m, u, v in depth pixels, width in m) of the object's own pixels, from the detector's label image
    (labels == index where the object is); None when its outline is too small or has too little depth.

    Better than the box: only the object's pixels count, not the floor, the wall or the table seen
    around and through it, and (u, v) is the middle of the object, not of its box (an L-shaped chair's
    box centre can be empty space). The nearest band is still used against the edge pixels."""
    ys, xs = np.nonzero(labels == index)
    if len(xs) < min_pixels:
        return None
    k = color_width / labels.shape[1]                       # label pixels -> colour pixels
    fx, fy, cx, cy = color_k
    dfx, dfy, dcx, dcy = depth_k
    u = ((xs + 0.5) * k - cx) / fx * dfx + dcx              # -> depth pixels, as in box_to_depth
    v = ((ys + 0.5) * k - cy) / fy * dfy + dcy
    h, w = depth.shape
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v = u[inside].astype(int), v[inside].astype(int)
    z = depth[v, u]
    good = np.isfinite(z) & (z >= min_depth) & (z <= max_depth)
    if good.sum() < max(min_pixels, min_valid * len(z)):
        return None
    d = nearest_band(z[good], min_depth, share, bin_size)
    us = u[good][np.abs(z[good] - d) < 0.3]                 # the object itself, not its edge's background
    if len(us) < 2:
        us = u[good]
    width = (np.percentile(us, 95) - np.percentile(us, 5) + k) / dfx * d   # its outline, not its box
    return d, float(u[good].mean()), float(v[good].mean()), float(width)


def nearest_band(valid, min_depth=0.3, share=0.15, bin_size=0.1):
    """The median of the nearest 10 cm depth band (with its neighbours) that holds at least `share` of
    the depths: the object in front, not what is seen beside or behind it."""
    bins = np.floor((valid - min_depth) / bin_size).astype(int)
    counts = np.bincount(bins)
    near = np.convolve(counts, [1, 1, 1], mode='same')        # a band and its two neighbours
    first = np.nonzero(near >= share * len(valid))[0]
    if len(first) == 0:
        return float(np.median(valid))
    b = first[0]
    band = valid[(bins >= b - 1) & (bins <= b + 1)]
    return float(np.median(band))


def back_project(u, v, z, k):
    """Pixel (u, v) at depth z (along the optical axis) -> point in the camera's optical frame."""
    fx, fy, cx, cy = k
    return ((u - cx) / fx * z, (v - cy) / fy * z, z)


def to_centre(p, depth_of_object):
    """The depth camera sees the object's front; its centre lies about half the object's depth further
    along the same ray (a 0.5 m chair would otherwise be mapped 0.25 m too close to the camera)."""
    n = math.sqrt(p[0] ** 2 + p[1] ** 2 + p[2] ** 2)
    k = (n + depth_of_object / 2) / n if n > 0 else 1.0
    return (p[0] * k, p[1] * k, p[2] * k)


@dataclass
class MappedObject:
    id: str
    cls: str
    x: float
    y: float
    z: float
    size: float
    score: float
    hits: int = 1
    misses: int = 0
    colors: dict = field(default_factory=dict)      # colour name -> times seen so
    pinned: bool = False                            # tagged by a mission: no detector can confirm or miss it
    first_seen: float = field(default_factory=time.monotonic)
    last_seen: float = field(default_factory=time.monotonic)
    photo: bytes = b''                              # the best view so far, as a JPEG
    photo_key: str = ''
    photo_quality: float = 0.0

    @property
    def color(self):
        """The colour most sightings agree on, or ''."""
        return max(self.colors, key=self.colors.get) if self.colors else ''


class ObjectMap:
    """Objects in the map frame. A sighting near an object of the same class refines it; anything else
    is a new object. An object counts (is published) once seen min_hits times, so a single wrong
    detection never shows up. It is dropped after frames in which the camera clearly looked at its spot
    and did not see it (someone took it away): at least max_misses of them in a row, and at least as many
    as the times it was seen (up to 30), so a chair seen often is not dropped because a person stood in front of it."""

    def __init__(self, merge_dist=0.5, min_hits=3, max_misses=10, forget_unconfirmed=10.0):
        self.merge_dist = merge_dist
        self.min_hits = min_hits
        self.max_misses = max_misses
        self.forget_unconfirmed = forget_unconfirmed
        self.objects = []
        self.counter = {}
        self.version = 0

    def confirmed(self):
        """Objects seen min_hits times. Where two of different classes lie within merge_dist (YOLO called one
        thing a chair from here and a suitcase from there), only the one seen most often counts: the
        majority of the views decides what it is. Tagged ones (pinned) always count."""
        out = []
        for o in sorted((o for o in self.objects if o.hits >= self.min_hits), key=lambda o: (not o.pinned, -o.hits)):
            if o.pinned or not any(p.cls != o.cls and math.hypot(p.x - o.x, p.y - o.y) <= self.merge_dist
                                   for p in out):
                out.append(o)
        return out

    def unsure(self):
        """Objects seen, but fewer than min_hits times yet: (object, sureness 0-1), the sureness being its
        mean detection score times the share of the sightings it still needs."""
        return [(o, o.score * o.hits / self.min_hits) for o in self.objects if o.hits < self.min_hits]

    def add(self, cls, x, y, z, size, score, now=None, color=''):
        now = time.monotonic() if now is None else now
        near = [o for o in self.objects if o.cls == cls and math.hypot(o.x - x, o.y - y) <= max(self.merge_dist, o.size)]
        if near:
            o = min(near, key=lambda o: math.hypot(o.x - x, o.y - y))
            w = min(o.hits, 20)               # later sightings still move it a little
            o.x, o.y, o.z = [(w * a + b) / (w + 1) for a, b in ((o.x, x), (o.y, y), (o.z, z))]
            k = min(o.hits, 8)                # size and sureness keep following the latest views
            o.size = (k * o.size + size) / (k + 1)
            o.score = (k * o.score + score) / (k + 1)
            o.hits += 1
            o.misses = 0
            if color:
                o.colors[color] = o.colors.get(color, 0) + 1
            o.last_seen = now
            if o.hits >= self.min_hits:
                self.version += 1
            return o
        n = self.counter[cls] = self.counter.get(cls, 0) + 1
        o = MappedObject(f'{cls}_{n}', cls, x, y, z, size, score, first_seen=now, last_seen=now,
                         colors={color: 1} if color else {})
        self.objects.append(o)
        return o

    def tag(self, cls, x, y, size=0.2, color='', now=None):
        """An object a mission found (also one the detector has no class for): on the map at once."""
        o = self.add(cls, x, y, 0.2, size, 1.0, now, color)
        o.hits = max(o.hits, self.min_hits)
        o.pinned = True
        self.version += 1
        return o

    def move(self, transform, which):
        """The objects with which(x) lie at transform (dx, dy, dyaw) from where they were; one that
        is now at the place of another of its class is that one."""
        c, s = math.cos(transform[2]), math.sin(transform[2])
        there = [o for o in self.objects if not which(o.x)]
        for o in [o for o in self.objects if which(o.x)]:
            o.x, o.y = transform[0] + c * o.x - s * o.y, transform[1] + s * o.x + c * o.y
            twin = next((k for k in there if k.cls == o.cls and
                         math.hypot(k.x - o.x, k.y - o.y) <= max(self.merge_dist, k.size)), None)
            if twin:
                twin.hits += o.hits
                twin.pinned = twin.pinned or o.pinned
                if o.photo_quality > twin.photo_quality:
                    twin.photo, twin.photo_key, twin.photo_quality = o.photo, o.photo_key, o.photo_quality
                self.objects.remove(o)
        self.version += 1

    def drop(self, which):
        self.objects = [o for o in self.objects if not which(o.x)]
        self.version += 1

    def missed(self, o):
        if o.pinned:
            return
        o.misses += 1
        if o.misses >= (max(self.max_misses, min(o.hits, 30)) if o.hits >= self.min_hits else 2):
            self.objects.remove(o)
            self.version += 1

    def prune(self, now=None):
        now = time.monotonic() if now is None else now
        old = [o for o in self.objects if o.hits < self.min_hits and now - o.last_seen > self.forget_unconfirmed]
        for o in old:
            self.objects.remove(o)

    def clear(self):
        self.objects.clear()
        self.counter.clear()
        self.version += 1

    def load(self, entries, now=None):
        """Objects saved with the map (save_objects: dicts with id, class, x, y, z, size, score), so
        the map shows them before the camera has seen them again. They count as confirmed, and like
        any object they are dropped after max_misses looks at their spot without seeing them."""
        now = time.monotonic() if now is None else now
        for e in entries:
            cls = str(e['class'])
            oid = str(e.get('id') or f'{cls}_{self.counter.get(cls, 0) + 1}')
            self.objects.append(MappedObject(oid, cls, float(e['x']), float(e['y']), float(e.get('z') or 0.0),
                                             float(e.get('size') or 0.2), float(e.get('score') or 0.5),
                                             hits=self.min_hits, first_seen=now, last_seen=now,
                                             colors={e['color']: self.min_hits} if e.get('color') else {},
                                             pinned=bool(e.get('pinned'))))
            tail = oid.rsplit('_', 1)[-1]
            n = int(tail) if tail.isdigit() else 0          # new ones of this class get the next number
            self.counter[cls] = max(self.counter.get(cls, 0), n)
        self.version += 1


class TargetTrack:
    """O4's rule for /mission/target_pose: 5 consecutive sightings of one object whose spread is at
    most 0.2 m. Each object of the target class gets its own group (sightings within join_dist), so
    several chairs in view do not mix into one spread that never agrees."""

    def __init__(self, n=5, max_spread=0.2, max_gap=2.0, join_dist=0.5):
        self.n, self.max_spread, self.max_gap, self.join_dist = n, max_spread, max_gap, join_dist
        self.groups = []                       # [deque of (x, y), time of the last sighting]

    def add(self, x, y, now=None):
        now = time.monotonic() if now is None else now
        self.groups = [g for g in self.groups if now - g[1] <= self.max_gap]
        near = [g for g in self.groups if math.hypot(g[0][-1][0] - x, g[0][-1][1] - y) <= self.join_dist]
        group = min(near, key=lambda g: math.hypot(g[0][-1][0] - x, g[0][-1][1] - y), default=None)
        if group is None:
            group = [deque(maxlen=self.n), now]
            self.groups.append(group)
        group[0].append((x, y))
        group[1] = now
        points = group[0]
        if len(points) < self.n:
            return None
        mx = sum(p[0] for p in points) / self.n
        my = sum(p[1] for p in points) / self.n
        if max(math.hypot(px - mx, py - my) for px, py in points) > self.max_spread:
            return None
        return mx, my

    def reset(self):
        self.groups = []
