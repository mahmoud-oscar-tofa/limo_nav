"""LightNav-0 training labels from a demonstration, no ROS: plain numpy, so it can be tested.

For each sampled frame (4 fps, like LightNav-0's video input):
- waypoints: the next `horizon` robot poses every `dt` s from /odom, as (forward_m, lateral_m, yaw_rad)
  in base_link at that frame (LightNav-0's ego frame; its MPC also uses 0.1 s steps, horizon 10)
- stop: the robot moves less than `stop_dist` over the rest of the demonstration (it has arrived)
- opos: the target's pixel (YOLO26 box centre of the target class) as LightNav-0's 48 x 27 grid id,
  0 = not visible
- apos: where the path goes in the image: the first waypoint at least `apos_ahead` m away projected
  with the camera model; rotate-left / rotate-right when it is behind the camera's view, stop when
  stop is set
- actions: the waypoints as RVQ codes of LightNav-0's action tokenizer (greedy residual nearest
  codeword per level, the inverse of lightnav.traj_vocab.RVQBundle.decode_waypoints)
"""
import math
import random

import numpy as np

# LightNav-0's pointing grid (lightnav/vln_utils.py, must stay identical)
POINT_GRID_W, POINT_GRID_H = 48, 27
POINT_CELLS = POINT_GRID_W * POINT_GRID_H
APOS_ROTL_ID, APOS_ROTR_ID, APOS_STOP_ID = 1 + POINT_CELLS, 2 + POINT_CELLS, 3 + POINT_CELLS


def encode_point_pixel(u, v, width, height):
    """(u, v) pixel -> grid id 1..1296, as lightnav.vln_utils.encode_point_pixel."""
    col = int(min(max(float(u) / max(float(width), 1.0), 0.0), 0.999999) * POINT_GRID_W)
    row = int(min(max(float(v) / max(float(height), 1.0), 0.0), 0.999999) * POINT_GRID_H)
    return 1 + row * POINT_GRID_W + col


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def sample_times(t0, t1, fps=4.0):
    """Frame times from t0 to t1 at fps."""
    n = int(math.floor((t1 - t0) * fps)) + 1
    return [t0 + k / fps for k in range(max(n, 0))]


def pose_at(times, poses, t):
    """(x, y, yaw) at t, interpolated in the odom history (times sorted, poses (N, 3)); None outside."""
    times = np.asarray(times)
    if t < times[0] or t > times[-1]:
        return None
    i = int(np.searchsorted(times, t))
    if i == 0 or times[i] == t:
        return np.asarray(poses[i], dtype=float)
    a, b = np.asarray(poses[i - 1], float), np.asarray(poses[i], float)
    f = (t - times[i - 1]) / (times[i] - times[i - 1])
    return np.array([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * wrap(b[2] - a[2])])


def to_ego(origin, pose):
    """pose (x, y, yaw) in origin's frame: (forward, lateral, yaw)."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - origin[2])])


def waypoints(times, poses, t, horizon=10, dt=0.1):
    """(horizon, 3) ego waypoints from t; the last pose repeats past the end of the recording."""
    origin = pose_at(times, poses, t)
    if origin is None:
        return None
    out = []
    for k in range(1, horizon + 1):
        p = pose_at(times, poses, min(t + k * dt, times[-1]))
        out.append(to_ego(origin, p))
    return np.array(out)


def is_stop(times, poses, t, stop_dist=0.05):
    """The robot moves less than stop_dist (m) from t to the end: it has arrived."""
    here = pose_at(times, poses, t)
    rest = [p for tt, p in zip(times, poses) if tt >= t]
    return all(math.hypot(p[0] - here[0], p[1] - here[1]) < stop_dist for p in rest)


def project(point_base, k, cam):
    """A point (x forward, y left, z up) in base_link -> (u, v) pixel, or None behind the camera.
    k = (fx, fy, cx, cy); cam = (x, y, z, yaw) of the camera (optical axis forward) in base_link."""
    fx, fy, cx, cy = k
    x, y, z = point_base[0] - cam[0], point_base[1] - cam[1], point_base[2] - cam[2]
    c, s = math.cos(-cam[3]), math.sin(-cam[3])
    x, y = c * x - s * y, s * x + c * y
    if x <= 0.05:
        return None
    return cx - fx * y / x, cy - fy * z / x


def apos_id(wps, stop, k, cam, size, ahead=0.5):
    """Affordance point id: where the path goes in the image."""
    if stop:
        return APOS_STOP_ID
    far = next((w for w in wps if math.hypot(w[0], w[1]) >= ahead), wps[-1])
    uv = project((far[0], far[1], 0.0), k, cam)
    w, h = size
    if uv is None or not (0 <= uv[0] < w):
        return APOS_ROTL_ID if math.atan2(far[1], far[0]) > 0 else APOS_ROTR_ID
    return encode_point_pixel(uv[0], min(max(uv[1], 0), h - 1), w, h)


def opos_id(box, size):
    """Object point id from the target's box centre (cx, cy) in the image, 0 when not seen."""
    if box is None:
        return 0
    return encode_point_pixel(box[0], box[1], size[0], size[1])


def se2_diffs(abs_wps):
    """Absolute ego waypoints -> per-step SE(2) differentials (inverse of traj_vocab.compose_to_abs)."""
    out, prev = [], np.zeros(3)
    for p in abs_wps:
        out.append(to_ego(prev, p))
        prev = np.asarray(p, float)
    return np.array(out)


def rvq_encode(codebooks, weights, abs_wps, representation='se2_diff'):
    """Waypoints (H, 3) -> one code per level, greedy residual nearest codeword."""
    feat = se2_diffs(abs_wps) if representation == 'se2_diff' else np.asarray(abs_wps, float)
    residual = feat.reshape(-1) * weights
    codes = []
    for cb in codebooks:
        i = int(np.argmin(((cb - residual) ** 2).sum(axis=1)))
        codes.append(i)
        residual = residual - cb[i]
    return codes


def rvq_decode(codebooks, weights, codes, horizon, representation='se2_diff'):
    """Codes -> (H, 3) waypoints, as lightnav.traj_vocab.RVQBundle.decode_waypoints."""
    recon = sum(cb[c] for cb, c in zip(codebooks, codes))
    feat = (recon / weights).reshape(horizon, 3)
    if representation != 'se2_diff':
        return feat
    out, x, y, th = [], 0.0, 0.0, 0.0
    for dx, dy, dth in feat:
        x, y = x + math.cos(th) * dx - math.sin(th) * dy, y + math.sin(th) * dx + math.cos(th) * dy
        th = float(wrap(th + dth))
        out.append((x, y, th))
    return np.array(out)


def answer(apos, opos, codes):
    """The assistant turn the dual-pointing RVQ checkpoint emits: <apos_K><opos_K><act_l0_a>..."""
    return f'<apos_{apos}><opos_{opos}>' + ''.join(f'<act_l{i}_{c}>' for i, c in enumerate(codes))


def split(traj_ids, seed=0, parts=(0.7, 0.15, 0.15)):
    """{traj_id: 'train' | 'val' | 'test'}, by trajectory with a fixed seed: no trajectory in two splits."""
    ids = sorted(set(traj_ids))
    random.Random(seed).shuffle(ids)
    n = len(ids)
    n_train = round(parts[0] * n)
    n_val = round(parts[1] * n)
    return {t: ('train' if i < n_train else 'val' if i < n_train + n_val else 'test') for i, t in enumerate(ids)}
