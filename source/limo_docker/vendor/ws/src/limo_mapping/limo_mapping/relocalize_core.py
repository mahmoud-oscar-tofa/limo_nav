"""Where am I on this map? Scan-to-map matching, global and local (pure numpy, no ROS).

The score of a pose is the share of the scan's points that land on the points of the map, weighted by
how close they land (a likelihood field). People and moved boxes lower the score of every pose alike,
so the best pose stays the right one.

There are two such fields. The wide one (within 12 cm) is for finding: a search in steps of 5 to 20 cm
would step over a narrow one. The close one (within 10 cm, half the weight at 7 cm) is for judging:
every search ends with steps of 2 cm and 0.25 deg on it, and every score that is returned comes from it.

global_search: every free cell on a `step` m grid that is at least `clearance` m from a wall,
`headings` headings each, with at most `coarse_beams` points; the best `keep` (one per 0.5 m / 20 deg)
are refined by local_search on all points. The answer is ambiguous when a different pose (more than
0.5 m or 20 deg away) scores within `margin` of the best: a long corridor, a symmetric room.

Points are (N x 2) in the robot frame (base_footprint), metres. Poses are (x, y, yaw) in the map.
"""
import math
from dataclasses import dataclass

import numpy as np

OCC = 65


@dataclass
class Match:
    x: float
    y: float
    yaw: float
    score: float


class MapModel:
    def __init__(self, grid, res, ox, oy, sigma=0.08, hit_dist=0.12, partial=False, min_share=0.4,
                 close_sigma=0.06, close_dist=0.1):
        """grid: int array (rows = y), -1 unknown, 0..100. partial: the points may reach beyond the
        map (joining two maps that only overlap): points in unknown space are left out of the score,
        as long as min_share of them are on the map."""
        self.grid = np.asarray(grid)
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.h, self.w = self.grid.shape
        occ = self.grid >= OCC
        self.dist = distance_cells(occ, cap=int(math.ceil(0.6 / self.res))) * self.res
        like, close = (np.where(self.dist <= most + 1e-6, np.exp(-self.dist ** 2 / (2 * s ** 2)), 0.0)
                       for s, most in ((sigma, hit_dist), (close_sigma, close_dist)))
        self.partial, self.min_share = partial, min_share
        if partial:
            self.known = (self.grid >= 0) | (like > 0)
        else:
            like[self.grid < 0] = close[self.grid < 0] = 0.0      # a point in unknown space does not fit
        self.like, self.close = like, close
        self.free = (self.grid >= 0) & (self.grid < OCC)

    def score_points(self, xs, ys, wide=False):
        """Mean likelihood of map points (any shape); outside the map counts 0. wide: for finding."""
        c = np.floor((xs - self.ox) / self.res).astype(np.int64)
        r = np.floor((ys - self.oy) / self.res).astype(np.int64)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        val = np.zeros(xs.shape)
        val[inside] = (self.like if wide else self.close)[r[inside], c[inside]]
        if not self.partial:
            return val.mean(axis=-1)
        known = np.zeros(xs.shape, bool)
        known[inside] = self.known[r[inside], c[inside]]
        return val.sum(axis=-1) / np.maximum(known.sum(axis=-1), self.min_share * xs.shape[-1])

    def score(self, points, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return float(self.score_points(x + c * points[:, 0] - s * points[:, 1],
                                       y + s * points[:, 0] + c * points[:, 1]))

    def candidates(self, step=0.2, clearance=0.15):
        """Free cell centres on a step grid, at least clearance from anything occupied."""
        k = max(1, int(round(step / self.res)))
        ok = self.free & (self.dist >= clearance)
        rr, cc = np.nonzero(ok[::k, ::k])
        rr, cc = rr * k, cc * k
        return np.stack([self.ox + (cc + 0.5) * self.res, self.oy + (rr + 0.5) * self.res], axis=1)


def distance_cells(occ, cap=12):
    """Approximate Euclidean distance (cells) to the nearest True cell, capped."""
    big = float(cap + 1)
    d = np.where(occ, 0.0, big)
    diag = math.sqrt(2)
    for _ in range(cap):
        p = np.pad(d, 1, constant_values=big)
        n = np.minimum.reduce([
            p[1:-1, 1:-1],
            p[:-2, 1:-1] + 1, p[2:, 1:-1] + 1, p[1:-1, :-2] + 1, p[1:-1, 2:] + 1,
            p[:-2, :-2] + diag, p[:-2, 2:] + diag, p[2:, :-2] + diag, p[2:, 2:] + diag])
        if np.array_equal(n, d):
            break
        d = n
    return np.minimum(d, big)


def subsample(points, n):
    if len(points) <= n:
        return points
    return points[np.linspace(0, len(points) - 1, n).astype(int)]


def local_search(model, points, pose, xy=0.15, xy_step=0.05, ang=math.radians(6), ang_step=math.radians(1)):
    """Best pose within +-xy m and +-ang of pose: a grid search in these steps, then one around its
    result in steps of 2 cm and 0.25 deg that has to fit closely. Returns Match."""
    found = grid_search(model, points, pose, np.arange(-xy, xy + 1e-9, xy_step),
                        np.arange(-ang, ang + 1e-9, ang_step), wide=True)
    fine = lambda reach, step: np.linspace(-reach, reach, 2 * math.ceil(reach / step - 1e-6) + 1)     # noqa: E731
    return grid_search(model, points, (found.x, found.y, found.yaw), fine(xy_step, 0.02),
                       fine(ang_step, math.radians(0.25)), wide=False)


def grid_search(model, points, pose, offs, turns, wide):
    """The best of all poses that lie offs (m, in x and in y) and turns (rad) from pose."""
    x0, y0, a0 = pose
    dx, dy = np.meshgrid(offs, offs)
    dx, dy = dx.ravel(), dy.ravel()
    best = Match(x0, y0, a0, -1.0)
    for a in a0 + turns:
        c, s = math.cos(a), math.sin(a)
        px = c * points[:, 0] - s * points[:, 1]
        py = s * points[:, 0] + c * points[:, 1]
        scores = model.score_points((x0 + dx)[:, None] + px[None, :], (y0 + dy)[:, None] + py[None, :], wide)
        i = int(np.argmax(scores))
        if scores[i] > best.score:
            best = Match(float(x0 + dx[i]), float(y0 + dy[i]), float(math.atan2(math.sin(a), math.cos(a))),
                         float(scores[i]))
    return best


def distinct(a, b, dist=0.5, ang=math.radians(20)):
    da = abs(math.atan2(math.sin(a.yaw - b.yaw), math.cos(a.yaw - b.yaw)))
    return math.hypot(a.x - b.x, a.y - b.y) > dist or da > ang


def global_search(model, points, step=0.2, headings=72, coarse_beams=60, keep=12, clearance=0.15, angles=None):
    """Returns (best Match, best Match of a distinct pose or None), refined. angles: only these
    headings (rad) instead of `headings` all around."""
    cands = model.candidates(step, clearance)
    if len(cands) == 0 or len(points) < 10:
        return None, None
    coarse = subsample(points, coarse_beams)
    rows = []                                     # (score, x, y, yaw)
    for a in (np.arange(headings) * 2 * math.pi / headings if angles is None else angles):
        c, s = math.cos(a), math.sin(a)
        px = c * coarse[:, 0] - s * coarse[:, 1]
        py = s * coarse[:, 0] + c * coarse[:, 1]
        sc = model.score_points(cands[:, :1] + px[None, :], cands[:, 1:] + py[None, :], wide=True)
        top = np.argsort(sc)[-keep * 4:]
        rows.extend((float(sc[i]), float(cands[i, 0]), float(cands[i, 1]), float(a)) for i in top)
    rows.sort(reverse=True)
    picked = []
    for sc, x, y, a in rows:
        m = Match(x, y, a, sc)
        if all(distinct(m, p) for p in picked):
            picked.append(m)
        if len(picked) >= keep:
            break
    refined = [local_search(model, points, (m.x, m.y, m.yaw), xy=step, ang=math.pi / headings * 1.5)
               for m in picked]
    refined = [local_search(model, points, (m.x, m.y, m.yaw)) for m in refined]
    refined.sort(key=lambda m: -m.score)
    best = refined[0]
    other = next((m for m in refined[1:] if distinct(m, best)), None)
    return best, other


def scan_points(ranges, angle_min, angle_inc, range_min, range_max, laser_pose=(0.0, 0.0, 0.0)):
    """LaserScan ranges -> (N x 2) points in the robot frame; no-return beams (0, inf, nan) dropped."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.05)) & (r < range_max)
    lx, ly, lyaw = laser_pose
    ang = a[ok] + lyaw
    return np.stack([lx + r[ok] * np.cos(ang), ly + r[ok] * np.sin(ang)], axis=1)


def transform(points, dx, dy, dyaw):
    c, s = math.cos(dyaw), math.sin(dyaw)
    return np.stack([dx + c * points[:, 0] - s * points[:, 1], dy + s * points[:, 0] + c * points[:, 1]], axis=1)


class Verdict:
    """What to do with the current estimate, given its score and the best one found."""

    def __init__(self, good=0.5, lost=0.3, better=0.15, margin=0.06):
        self.good, self.lost, self.better, self.margin = good, lost, better, margin

    def accept_global(self, best, other):
        """A global result is used only when it fits well and nothing distinct fits about as well."""
        if best is None or best.score < self.good:
            return False
        return other is None or best.score - other.score >= self.margin

    def correct(self, current, found):
        """Replace the current estimate (its score) by found? Only when it is clearly wrong."""
        return found is not None and found.score >= self.good and found.score - current >= self.better
