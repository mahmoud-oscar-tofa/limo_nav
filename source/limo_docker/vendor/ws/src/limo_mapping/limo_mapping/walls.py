"""Straight walls instead of scattered pixels (pure numpy, no ROS).

A LiDAR map draws a wall as a band of occupied cells that wanders by a cell or two. straighten()
finds the walls as line segments and draws each one as a straight line of even thickness:

1. Specks: occupied groups smaller than `min_blob` cells with nothing else occupied within 2 cells
   are free (a stray return, a person walking past).
2. Lines (Hough transform): the angle / offset with the most occupied cells, its cells within
   `tol` m, split into runs where the gap along the line is at most `max_gap` m. A run of at least
   `min_len` m that covers at least `density` of its length is a wall. Its cells are taken out and
   the next line is searched, until no run qualifies.
3. Square: the room's main direction is the length-weighted mean of the segment angles modulo
   90 deg. A segment within `snap_deg` of it or of its perpendicular is turned onto it around its
   middle. Collinear segments (same direction, offset within `tol`) with a gap up to `merge_gap` m
   are joined; a door (a wider gap) stays open.
4. Drawing: the walls' cells are cleared and each segment is drawn `thickness` m thick. Occupied
   cells that belong to no wall (furniture) stay when their group has at least `min_blob` cells.
   Unknown holes of at most `max_hole` cells surrounded by free space are free.

Values: -1 unknown, 0 free, 100 occupied (nav_msgs/OccupancyGrid). x = column, y = row, in metres
from the grid's corner (add the map origin for map coordinates).
"""
import math
from dataclasses import dataclass

import numpy as np

OCC = 65            # a cell at or above this is occupied


@dataclass
class Segment:
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def length(self):
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)

    @property
    def angle(self):
        """Direction in [0, pi)."""
        return math.atan2(self.y2 - self.y1, self.x2 - self.x1) % math.pi


def components(mask):
    """Labels of the 8-connected groups of True cells: (labels, sizes), label 0 = background."""
    labels = np.zeros(mask.shape, np.int32)
    sizes = [0]
    h, w = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if labels[r0, c0]:
            continue
        n = len(sizes)
        labels[r0, c0] = n
        stack, size = [(r0, c0)], 0
        while stack:
            r, c = stack.pop()
            size += 1
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not labels[rr, cc]:
                        labels[rr, cc] = n
                        stack.append((rr, cc))
        sizes.append(size)
    return labels, np.array(sizes)


def dilate(mask, n=1):
    out = mask.copy()
    for _ in range(n):
        m = out.copy()
        m[1:, :] |= out[:-1, :]
        m[:-1, :] |= out[1:, :]
        m[:, 1:] |= out[:, :-1]
        m[:, :-1] |= out[:, 1:]
        out = m
    return out


def remove_specks(occ, min_blob=3):
    """Occupied groups smaller than min_blob with no other occupied cell within 2 cells."""
    labels, sizes = components(occ)
    small = np.isin(labels, np.nonzero(sizes < min_blob)[0]) & occ
    big = occ & ~small
    lonely = small & ~dilate(big, 2)
    return occ & ~lonely


def find_segments(points, res, tol=0.06, min_len=0.3, max_gap=0.15, density=0.6, angles=180):
    """Hough line extraction on cell centres (N x 2, metres). Returns [(Segment, inlier index array)]."""
    if len(points) < 2:
        return []
    theta = np.arange(angles) * math.pi / angles
    cos, sin = np.cos(theta), np.sin(theta)
    rho_res = res
    rho_all = points[:, :1] * cos + points[:, 1:] * sin            # N x angles
    rmin = rho_all.min()
    bins = np.round((rho_all - rmin) / rho_res).astype(np.int64)
    nb = int(bins.max()) + 1
    acc = np.zeros((angles, nb), np.int64)
    idx = np.arange(angles)
    for b in bins:
        acc[idx, b] += 1
    alive = np.ones(len(points), bool)
    out = []
    tries = 0
    while alive.sum() >= 4 and tries < 400:
        a, b = np.unravel_index(np.argmax(acc), acc.shape)
        if acc[a, b] < 4:
            break
        tries += 1
        rho = rmin + b * rho_res
        d = points[:, 0] * cos[a] + points[:, 1] * sin[a] - rho
        near = np.nonzero(alive & (np.abs(d) <= tol))[0]
        found = False
        if len(near) >= 4:
            # least squares refit, then the runs along it
            p = points[near]
            centre = p.mean(axis=0)
            u = np.array([-sin[a], cos[a]])
            nrm = np.array([cos[a], sin[a]])
            off = (p - centre) @ nrm
            if len(p) >= 3:                      # small tilt fix from the inliers themselves
                t = (p - centre) @ u
                if np.ptp(t) > 0:
                    slope = np.polyfit(t, off, 1)[0]
                    u = u + slope * nrm
                    u /= np.linalg.norm(u)
                    nrm = np.array([u[1], -u[0]])
            d2 = np.abs((points - centre) @ nrm)
            near = np.nonzero(alive & (d2 <= tol))[0]
            t = (points[near] - centre) @ u
            order = np.argsort(t)
            t, near = t[order], near[order]
            start = 0
            for i in range(1, len(t) + 1):
                if i == len(t) or t[i] - t[i - 1] > max_gap:
                    run = near[start:i]
                    length = t[i - 1] - t[start] + res
                    if length >= min_len and len(run) * res >= density * length:
                        c0, c1 = centre + u * t[start], centre + u * t[i - 1]
                        out.append((Segment(c0[0], c0[1], c1[0], c1[1]), run))
                        found = True
                        alive[run] = False
                        for bb in bins[run]:
                            acc[idx, bb] -= 1
                    start = i
        if not found:
            acc[a, b] = 0                         # nothing at this peak: look elsewhere
    return out


def main_direction(segments):
    """Length-weighted mean of the segment angles modulo 90 deg, in [0, pi/2)."""
    if not segments:
        return 0.0
    w = np.array([s.length for s in segments])
    a = np.array([s.angle for s in segments]) * 4          # period pi/2 -> 2 pi
    return (math.atan2((w * np.sin(a)).sum(), (w * np.cos(a)).sum()) / 4) % (math.pi / 2)


def snap(segments, direction, snap_deg=6.0):
    out = []
    lim = math.radians(snap_deg)
    for s in segments:
        best = None
        for target in (direction, direction + math.pi / 2):
            diff = (s.angle - target + math.pi / 2) % math.pi - math.pi / 2
            if abs(diff) <= lim:
                best = target
        if best is None:
            out.append(s)
            continue
        mx, my = (s.x1 + s.x2) / 2, (s.y1 + s.y2) / 2
        half = s.length / 2
        ux, uy = math.cos(best), math.sin(best)
        out.append(Segment(mx - ux * half, my - uy * half, mx + ux * half, my + uy * half))
    return out


def merge(segments, tol=0.06, merge_gap=0.25):
    """Join collinear segments whose ends are at most merge_gap apart."""
    segs = list(segments)
    changed = True
    while changed:
        changed = False
        for i in range(len(segs)):
            for j in range(i + 1, len(segs)):
                a, b = segs[i], segs[j]
                da = (a.angle - b.angle + math.pi / 2) % math.pi - math.pi / 2
                if abs(da) > math.radians(1.0):
                    continue
                ux, uy = math.cos(a.angle), math.sin(a.angle)
                nx, ny = -uy, ux
                off = ((b.x1 + b.x2) / 2 - a.x1) * nx + ((b.y1 + b.y2) / 2 - a.y1) * ny
                if abs(off) > tol:
                    continue
                ta = sorted([0.0, (a.x2 - a.x1) * ux + (a.y2 - a.y1) * uy])
                tb = sorted([(b.x1 - a.x1) * ux + (b.y1 - a.y1) * uy, (b.x2 - a.x1) * ux + (b.y2 - a.y1) * uy])
                gap = max(tb[0] - ta[1], ta[0] - tb[1])
                if gap > merge_gap:
                    continue
                lo, hi = min(ta[0], tb[0]), max(ta[1], tb[1])
                wa, wb = a.length, b.length
                o = off * wb / (wa + wb)            # the longer one decides where the wall is
                x0, y0 = a.x1 + nx * o, a.y1 + ny * o
                segs[i] = Segment(x0 + ux * lo, y0 + uy * lo, x0 + ux * hi, y0 + uy * hi)
                segs.pop(j)
                changed = True
                break
            if changed:
                break
    return segs


def drop_shadows(segments, max_off=0.15, overlap=0.8):
    """A shorter segment parallel to a longer one, within max_off of it and lying along it for at
    least `overlap` of its length, is the same wall seen twice (a few cm of drift while mapping)."""
    segs = sorted(segments, key=lambda s: -s.length)
    out = []
    for s in segs:
        shadow = False
        for big in out:
            da = (s.angle - big.angle + math.pi / 2) % math.pi - math.pi / 2
            if abs(da) > math.radians(3.0):
                continue
            ux, uy = math.cos(big.angle), math.sin(big.angle)
            off = ((s.x1 + s.x2) / 2 - big.x1) * -uy + ((s.y1 + s.y2) / 2 - big.y1) * ux
            if abs(off) > max_off:
                continue
            t = sorted([(s.x1 - big.x1) * ux + (s.y1 - big.y1) * uy, (s.x2 - big.x1) * ux + (s.y2 - big.y1) * uy])
            inside = max(0.0, min(t[1], big.length) - max(t[0], 0.0))
            if inside >= overlap * s.length:
                shadow = True
                break
        if not shadow:
            out.append(s)
    return out


def draw(shape, res, segments, thickness=0.1):
    """Cells within thickness / 2 of a segment (cell centres)."""
    h, w = shape
    mask = np.zeros(shape, bool)
    half = thickness / 2 + 1e-6
    for s in segments:
        x0, x1 = sorted((s.x1, s.x2))
        y0, y1 = sorted((s.y1, s.y2))
        c0, c1 = max(0, int((x0 - half) / res)), min(w - 1, int((x1 + half) / res) + 1)
        r0, r1 = max(0, int((y0 - half) / res)), min(h - 1, int((y1 + half) / res) + 1)
        if c1 < c0 or r1 < r0:
            continue
        cc, rr = np.meshgrid(np.arange(c0, c1 + 1), np.arange(r0, r1 + 1))
        px, py = (cc + 0.5) * res, (rr + 0.5) * res
        dx, dy = s.x2 - s.x1, s.y2 - s.y1
        L2 = dx * dx + dy * dy
        t = np.clip(((px - s.x1) * dx + (py - s.y1) * dy) / L2, 0, 1) if L2 > 0 else 0
        d = np.hypot(px - (s.x1 + t * dx), py - (s.y1 + t * dy))
        mask[rr[d <= half], cc[d <= half]] = True
    return mask


def fill_holes(grid, max_hole=6):
    unknown = grid < 0
    labels, sizes = components(unknown)
    out = grid.copy()
    h, w = grid.shape
    for n in np.nonzero((sizes > 0) & (sizes <= max_hole))[0]:
        cells = labels == n
        ring = dilate(cells, 1) & ~cells
        rr, cc = np.nonzero(cells)
        if rr.min() == 0 or cc.min() == 0 or rr.max() == h - 1 or cc.max() == w - 1:
            continue
        if np.all(grid[ring] == 0):
            out[cells] = 0
    return out


def straighten(grid, res, tol=0.06, min_len=0.3, max_gap=0.15, density=0.6, snap_deg=6.0,
               merge_gap=0.25, thickness=0.1, min_blob=3, max_hole=6):
    """Returns (new grid, [Segment]) for an int8/int grid (-1, 0..100)."""
    grid = np.asarray(grid).astype(np.int16)
    occ = grid >= OCC
    occ = remove_specks(occ, min_blob)
    rr, cc = np.nonzero(occ)
    points = np.stack([(cc + 0.5) * res, (rr + 0.5) * res], axis=1) if len(rr) else np.zeros((0, 2))
    found = find_segments(points, res, tol, min_len, max_gap, density)
    direction = main_direction([s for s, _ in found])
    lim = math.radians(snap_deg)
    in_wall = np.zeros(len(points), bool)
    segs = []
    for seg, run in found:
        square = any(abs((seg.angle - t + math.pi / 2) % math.pi - math.pi / 2) <= lim
                     for t in (direction, direction + math.pi / 2))
        if not square and seg.length < 2 * min_len:
            continue                     # a short slanted piece: the edge of furniture, kept as it is
        in_wall[run] = True
        segs.append(seg)
    segs = drop_shadows(merge(snap(segs, direction, snap_deg), 2 * tol, merge_gap))

    out = grid.copy()
    out[(grid >= OCC) & ~occ] = 0                                    # specks
    out[rr[in_wall], cc[in_wall]] = 0                                # walls are redrawn below
    rest = np.zeros(grid.shape, bool)
    rest[rr[~in_wall], cc[~in_wall]] = True                          # furniture and the like
    labels, sizes = components(rest)
    keep = rest & np.isin(labels, np.nonzero(sizes >= min_blob)[0])
    walls = draw(grid.shape, res, segs, thickness)
    near_wall = draw(grid.shape, res, segs, thickness + 2 * tol)
    keep &= ~near_wall                                               # the rest of a wall's band
    out[rest & ~keep] = 0
    out[keep | walls] = 100
    out = fill_holes(out, max_hole)
    return out.astype(np.int8), segs


# -------------------------------------------------- walls or furniture

def close_corners(segments, reach=0.35):
    """Walls that meet at 90 deg get a real corner: where two perpendicular segments almost touch
    (both reach the crossing point within `reach` m, or one ends next to the middle of the other),
    the ends are moved onto the crossing point. Wider gaps (a door next to a corner) stay open."""
    segs = [Segment(s.x1, s.y1, s.x2, s.y2) for s in segments]

    def ends(s, p):
        """(distance from p to the nearest end of s, is that end the second one, p lies on s)"""
        d1, d2 = math.dist((s.x1, s.y1), p), math.dist((s.x2, s.y2), p)
        ux, uy = math.cos(math.atan2(s.y2 - s.y1, s.x2 - s.x1)), math.sin(math.atan2(s.y2 - s.y1, s.x2 - s.x1))
        t = (p[0] - s.x1) * ux + (p[1] - s.y1) * uy
        return min(d1, d2), d2 < d1, 0.0 <= t <= s.length

    def move(s, second, p):
        if second:
            s.x2, s.y2 = p
        else:
            s.x1, s.y1 = p

    for i, a in enumerate(segs):
        for b in segs[i + 1:]:
            if a.length == 0 or b.length == 0 or abs(math.cos(a.angle - b.angle)) > 0.1:
                continue
            ax, ay, bx, by = a.x2 - a.x1, a.y2 - a.y1, b.x2 - b.x1, b.y2 - b.y1
            t = ((b.x1 - a.x1) * by - (b.y1 - a.y1) * bx) / (ax * by - ay * bx)
            p = (a.x1 + t * ax, a.y1 + t * ay)
            (da, a2, on_a), (db, b2, on_b) = ends(a, p), ends(b, p)
            if (da <= reach or on_a) and (db <= reach or on_b):
                if da <= reach:
                    move(a, a2, p)
                if db <= reach:
                    move(b, b2, p)
    return segs


def island(solid, seg, res, reach=2.5):
    """The cells of the thing seg belongs to when it stands free in the room, else None.

    solid: cells that are not free (occupied or unknown). From the segment's own cells the connected
    solid cells are followed. A wall is connected to the unknown space behind it, so that runs to the
    edge of the map or gets larger than `reach` m; a table, a box or a cupboard in the room is closed
    in by free floor."""
    h, w = solid.shape
    n = max(1, int(seg.length / res))
    todo, seen = [], set()
    for k in range(n + 1):
        r = int((seg.y1 + (seg.y2 - seg.y1) * k / n) / res)
        c = int((seg.x1 + (seg.x2 - seg.x1) * k / n) / res)
        if 0 <= r < h and 0 <= c < w and solid[r, c] and (r, c) not in seen:
            seen.add((r, c))
            todo.append((r, c))
    if not todo:
        return []
    limit = int(reach / res)
    r0, r1 = min(r for r, _ in todo), max(r for r, _ in todo)
    c0, c1 = min(c for _, c in todo), max(c for _, c in todo)
    while todo:
        r, c = todo.pop()
        if r in (0, h - 1) or c in (0, w - 1):
            return None
        r0, r1, c0, c1 = min(r0, r), max(r1, r), min(c0, c), max(c1, c)
        if r1 - r0 > limit or c1 - c0 > limit:
            return None
        for cell in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if solid[cell] and cell not in seen:
                seen.add(cell)
                todo.append(cell)
    return list(seen)


def room_walls(grid, res, segments, min_wall=0.4, thickness=0.1):
    """The room without its furniture: (clean grid, wall segments with closed corners).

    grid, segments: what straighten() returned. Table and chair legs are no segments and table edges,
    boxes and cupboards are islands in free space (see island): both become free floor. Only for
    showing and saving: planning and localization keep using the grid with the furniture in it."""
    grid = np.asarray(grid)
    solid = ~((grid >= 0) & (grid < OCC))
    out = grid.copy()
    out[grid >= OCC] = 0
    walls = []
    for s in segments:
        cells = island(solid, s, res)
        if cells is None:
            if s.length >= min_wall:
                walls.append(s)
        else:
            for r, c in cells:
                out[r, c] = 0
    walls = close_corners(walls)
    out[draw(grid.shape, res, walls, thickness)] = 100
    return out, walls
