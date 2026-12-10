from target_search.progress import Progress


def test_getting_closer_is_fine():
    p = Progress(0.0)
    for t in range(0, 100, 5):
        p.update(t, 20.0 - 0.1 * t)       # 0.5 m every 5 s
        assert p.stuck(t) is None


def test_no_progress_for_window_is_stuck():
    p = Progress(0.0, window=30.0)
    p.update(1.0, 3.0)
    for t in range(2, 31):
        p.update(t, 2.9 + 0.05 * (t % 2))  # wobbling, never 0.25 m closer
    assert p.stuck(30.0) is None
    assert 'closer' in p.stuck(31.5)


def test_time_limit():
    p = Progress(0.0, limit=60.0)
    for t in range(0, 61, 5):
        p.update(t, 100.0 - t)
    assert p.stuck(60.0) is None
    assert 'more than 60' in p.stuck(61.0)


def test_no_path_yet_counts_from_the_start():
    p = Progress(0.0, window=30.0)
    p.update(10.0, 0.0)
    assert p.stuck(25.0) is None
    assert p.stuck(31.0) is not None
