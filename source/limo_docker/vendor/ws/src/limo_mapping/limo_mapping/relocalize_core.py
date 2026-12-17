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

Landmarks: small separate things (chair and table legs, posts) are found in the scan and on the map. The
pattern they make is matched (landmark_poses): every pair of scan landmarks is tried on every pair of map
landmarks as far apart, and a pose counts when more of the scan's landmarks then land on map landmarks.
Rooms full of chairs look alike from many places by their walls, but not by where the legs stand. Those
poses join the global search; between poses that fit about as well, the one more landmarks agree on wins.

Points are (N x 2) in the robot frame (base_footprint), metres. Poses are (x, y, yaw) in the map.
"""
import math
from dataclasses import dataclass

import numpy as np

from limo_mapping.walls import components

OCC = 65
LEG = 0.15          # m: a landmark (chair or table leg, post) is at most this wide
GAP = 0.15          # m of free space around it
AGREE = 0.1         # m: a scan landmark this close to a map landmark agrees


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
        self._landmarks = self._near = None

    def landmarks(self):
        """(K x 2) map landmarks, and the cells within AGREE of one (bool grid); worked out once."""
        if self._landmarks is None:
            self._landmarks = map_landmarks(self.grid, self.res, self.ox, self.oy)
            mark = np.zeros((self.h, self.w), bool)
            c = np.floor((self._landmarks[:, 0] - self.ox) / self.res).astype(int)
            r = np.floor((self._landmarks[:, 1] - self.oy) / self.res).astype(int)
            mark[r, c] = True
            k = int(math.ceil(AGREE / self.res))
            self._near = distance_cells(mark, cap=k + 1) <= k
        return self._landmarks, self._near

    def support(self, scan_marks, pose):
        """How many scan landmarks (robot frame) land on a map landmark from pose."""
        if len(scan_marks) == 0:
            return 0
        _, near = self.landmarks()
        p = transform(scan_marks, *pose)
        c = np.floor((p[:, 0] - self.ox) / self.res).astype(int)
        r = np.floor((p[:, 1] - self.oy) / self.res).astype(int)
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        return int(near[r[ok], c[ok]].sum())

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


def map_landmarks(grid, res, ox, oy, leg=LEG, gap=GAP):
    """(K x 2) centres of the small occupied blobs of grid with gap m of nothing else around them."""
    occ = np.asarray(grid) >= OCC
    labels, sizes = components(occ)
    n = len(sizes)
    if n <= 1:
        return np.zeros((0, 2))
    rr, cc = np.nonzero(occ)
    idx = labels[rr, cc]
    lo_r, hi_r, lo_c, hi_c = (np.full(n, f) for f in (1e9, -1.0, 1e9, -1.0))
    np.minimum.at(lo_r, idx, rr)
    np.maximum.at(hi_r, idx, rr)
    np.minimum.at(lo_c, idx, cc)
    np.maximum.at(hi_c, idx, cc)
    most = leg / res + 1
    small = (hi_r - lo_r + 1 <= most) & (hi_c - lo_c + 1 <= most)
    small[0] = False
    mid_r = np.bincount(idx, rr, n) / np.maximum(sizes, 1)
    mid_c = np.bincount(idx, cc, n) / np.maximum(sizes, 1)
    # nothing else occupied in a square of leg / 2 + gap around it: summed-area table
    total = np.pad(occ.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    h, w = occ.shape
    k = int(math.ceil((leg / 2 + gap) / res))
    out = []
    for i in np.nonzero(small)[0]:
        r0, r1 = max(int(mid_r[i]) - k, 0), min(int(mid_r[i]) + k + 1, h)
        c0, c1 = max(int(mid_c[i]) - k, 0), min(int(mid_c[i]) + k + 1, w)
        if total[r1, c1] - total[r0, c1] - total[r1, c0] + total[r0, c0] == sizes[i]:
            out.append((ox + (mid_c[i] + 0.5) * res, oy + (mid_r[i] + 0.5) * res))
    return np.array(out).reshape(-1, 2)


def scan_landmarks(points, leg=LEG, gap=GAP, most=30):
    """(K x 2) centres of the small separate things in a scan (points in beam order, robot frame): a run
    of points without a jump over 6 cm, at most leg m across, with the next points on both sides at least gap
    m farther away (or none): a leg in front of the room, not a piece of a wall. The nearest most."""
    if len(points) == 0:
        return np.zeros((0, 2))
    jumps = np.nonzero(np.hypot(*np.diff(points, axis=0).T) > 0.06)[0] + 1
    r = np.hypot(points[:, 0], points[:, 1])
    out = []
    for run in np.split(np.arange(len(points)), jumps):
        p = points[run]
        if np.hypot(*(p.max(axis=0) - p.min(axis=0))) > leg:
            continue
        near = r[run].min()
        if all(not 0 <= nb < len(points) or r[nb] >= near + gap for nb in (run[0] - 1, run[-1] + 1)):
            out.append(p.mean(axis=0))
    out = np.array(out).reshape(-1, 2)
    return out[np.argsort(np.hypot(out[:, 0], out[:, 1]))[:most]]


def landmark_poses(model, points, tol=0.06, need=3, keep=8, pairs=40, longest=5.0):
    """Poses where the scan's landmarks fall on the map's: the longest `pairs` pairs of scan landmarks, each
    tried on every pair of map landmarks as far apart (within tol m), both ways round. A pose counts when need
    or more scan landmarks agree. Returns the best keep distinct ones as Match, score = landmarks agreeing."""
    marks = scan_landmarks(points)
    found, near = model.landmarks()
    if len(marks) < need or len(found) < need:
        return []
    i, j = np.triu_indices(len(found), 1)
    dm = np.hypot(*(found[j] - found[i]).T)
    keep_m = dm < longest
    i, j, dm = i[keep_m], j[keep_m], dm[keep_m]
    order = np.argsort(dm)
    i, j, dm = np.concatenate([i[order], j[order]]), np.concatenate([j[order], i[order]]), np.concatenate([dm[order]] * 2)
    order = np.argsort(dm, kind='stable')
    i, j, dm = i[order], j[order], dm[order]
    si, sj = np.triu_indices(len(marks), 1)
    ds = np.hypot(*(marks[sj] - marks[si]).T)
    rows = []                                       # (agreeing, x, y, yaw)
    for a in np.argsort(-ds)[:pairs]:
        lo, hi = np.searchsorted(dm, [ds[a] - tol, ds[a] + tol])
        if hi <= lo:
            continue
        sl = slice(lo, min(hi, lo + 3000))
        s1, s2 = marks[si[a]], marks[sj[a]]
        m1, m2 = found[i[sl]], found[j[sl]]
        yaw = np.arctan2(m2[:, 1] - m1[:, 1], m2[:, 0] - m1[:, 0]) - math.atan2(s2[1] - s1[1], s2[0] - s1[0])
        c, s = np.cos(yaw), np.sin(yaw)
        tx, ty = m1[:, 0] - (c * s1[0] - s * s1[1]), m1[:, 1] - (s * s1[0] + c * s1[1])
        X = tx[:, None] + c[:, None] * marks[:, 0] - s[:, None] * marks[:, 1]
        Y = ty[:, None] + s[:, None] * marks[:, 0] + c[:, None] * marks[:, 1]
        cols = np.floor((X - model.ox) / model.res).astype(int)
        rws = np.floor((Y - model.oy) / model.res).astype(int)
        ok = (cols >= 0) & (cols < model.w) & (rws >= 0) & (rws < model.h)
        votes = np.where(ok, near[np.where(ok, rws, 0), np.where(ok, cols, 0)], False).sum(axis=1)
        for k in np.nonzero(votes >= need)[0]:
            rows.append((int(votes[k]), float(tx[k]), float(ty[k]), float(math.atan2(s[k], c[k]))))
    rows.sort(reverse=True)
    picked = []
    for v, x, y, a in rows:
        m = Match(x, y, a, float(v))
        if all(distinct(m, p) for p in picked):
            picked.append(m)
        if len(picked) >= keep:
            break
    return picked


def by_landmarks(model, points, match, margin=0.06, need=4):
    """match, or a distinct pose that fits the scan about as well (within margin) and on which clearly
    more landmarks agree (need or more, 2 more than on match): the same walls, but the legs stand right."""
    marks = scan_landmarks(points)
    if len(marks) < need:
        return match
    have = model.support(marks, (match.x, match.y, match.yaw))
    best, most = match, have
    for m in landmark_poses(model, points):
        if not distinct(m, match):
            continue
        m = local_search(model, points, (m.x, m.y, m.yaw))
        n = model.support(marks, (m.x, m.y, m.yaw))
        if m.score >= match.score - margin and n >= max(need, have + 2) and n > most:
            best, most = m, n
    return best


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
    # where the legs fit: these may lie between the grid's steps and headings
    refined += [m for m in landmark_poses(model, points) if all(distinct(m, p) for p in refined)]
    refined = [local_search(model, points, (m.x, m.y, m.yaw)) for m in refined]
    refined.sort(key=lambda m: -m.score)
    best = refined[0]
    marks = scan_landmarks(points)
    if len(marks) >= 3:                         # about as good a fit: the one more landmarks agree on
        support = {id(m): model.support(marks, (m.x, m.y, m.yaw)) for m in refined}
        best = max((m for m in refined if m.score >= best.score - 0.06), key=lambda m: (support[id(m)], m.score))
    other = next((m for m in refined if m is not best and distinct(m, best)), None)
    if other is not None and len(marks) >= 4 and support[id(best)] >= max(4, support[id(other)] + 2):
        other = None                            # the walls fit both, the legs only this one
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
