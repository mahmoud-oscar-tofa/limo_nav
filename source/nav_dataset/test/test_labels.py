import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import labels  # noqa: E402


def straight(speed=0.3, turn=0.0, seconds=5.0, rate=50.0):
    """Odom of a drive: x, y, yaw every 1/rate s, then 1 s standing still."""
    t, p, x, y, yaw = [], [], 0.0, 0.0, 0.3
    for k in range(int(seconds * rate)):
        t.append(k / rate)
        p.append((x, y, yaw))
        x += speed / rate * math.cos(yaw)
        y += speed / rate * math.sin(yaw)
        yaw += turn / rate
    for k in range(int(rate)):
        t.append(seconds + k / rate)
        p.append((x, y, yaw))
    return np.array(t), np.array(p)


def test_waypoints_are_ego_and_stop_at_the_end():
    t, p = straight()
    w = labels.waypoints(t, p, 1.0)
    assert w.shape == (10, 3)
    assert np.allclose(w[:, 1], 0, atol=1e-6) and np.allclose(w[:, 2], 0, atol=1e-6)   # straight ahead
    assert math.isclose(w[-1, 0], 0.3, abs_tol=1e-3)                                     # 1 s at 0.3 m/s
    assert not labels.is_stop(t, p, 1.0)
    assert labels.is_stop(t, p, 5.2)


def test_turning_goes_left():
    t, p = straight(turn=0.5)
    w = labels.waypoints(t, p, 1.0)
    assert w[-1, 1] > 0 and w[-1, 2] > 0


def rvq_bundle(horizon=10, rng=np.random.default_rng(0)):
    """A small RVQ tokenizer fitted to turning drives, like LightNav-0's (se2_diff, 3 levels)."""
    feats = []
    for v in np.linspace(0, 0.5, 11):
        for w in np.linspace(-1, 1, 21):
            t, p = straight(v, w, 3.0)
            feats.append(labels.se2_diffs(labels.waypoints(t, p, 1.0)).reshape(-1))
    feats = np.array(feats)
    weights = np.ones(3 * horizon, np.float32) * 10
    residual, books = feats * weights, []
    for size in (64, 32, 16):
        idx = rng.choice(len(residual), size, replace=False)
        cb = residual[idx].copy()
        for _ in range(10):        # k-means
            a = np.argmin(((residual[:, None] - cb[None]) ** 2).sum(-1), axis=1)
            for k in range(size):
                if (a == k).any():
                    cb[k] = residual[a == k].mean(0)
        a = np.argmin(((residual[:, None] - cb[None]) ** 2).sum(-1), axis=1)
        residual = residual - cb[a]
        books.append(cb.astype(np.float32))
    return books, weights


def test_rvq_round_trip_within_5_cm():
    books, weights = rvq_bundle()
    t, p = straight(0.3, 0.4, 3.0)
    w = labels.waypoints(t, p, 1.0)
    codes = labels.rvq_encode(books, weights, w)
    back = labels.rvq_decode(books, weights, codes, 10)
    assert np.max(np.linalg.norm(back[:, :2] - w[:, :2], axis=1)) < 0.05
    assert labels.answer(5, 0, codes).startswith('<apos_5><opos_0><act_l0_')


def test_pointing_ids():
    assert labels.encode_point_pixel(0, 0, 640, 480) == 1
    assert labels.encode_point_pixel(639, 479, 640, 480) == labels.POINT_CELLS
    k, cam = (387.0, 387.0, 320.0, 240.0), (0.17, 0.0, 0.19, 0.0)
    ahead = np.array([[0.6 + 0.1 * i, 0, 0] for i in range(10)])
    assert 1 <= labels.apos_id(ahead, False, k, cam, (640, 480)) <= labels.POINT_CELLS
    left = np.array([[0.0, 0.6, 1.5]] * 10)
    assert labels.apos_id(left, False, k, cam, (640, 480)) == labels.APOS_ROTL_ID
    assert labels.apos_id(ahead, True, k, cam, (640, 480)) == labels.APOS_STOP_ID
    assert labels.opos_id(None, (640, 480)) == 0


def test_split_by_trajectory():
    ids = [f'{i:04d}' for i in range(40)]
    s = labels.split(ids + ids[:5], seed=1)
    assert sorted(s) == ids
    counts = {k: list(s.values()).count(k) for k in ('train', 'val', 'test')}
    assert counts == {'train': 28, 'val': 6, 'test': 6}
    assert s == labels.split(ids, seed=1)
