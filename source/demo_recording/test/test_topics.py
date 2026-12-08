from demo_recording.topics import TOPICS, problems


def stream(rate, seconds, start=0.0):
    n = int(rate * seconds)
    return [start + i / rate for i in range(n)]


def good():
    s = {t: stream(10, 5) for t in TOPICS}
    s['/odom'] = stream(50, 5)
    s['/camera/color/image_raw/compressed'] = stream(15, 5)
    s['/tf_static'] = [0.0]
    s['/vln/instruction'] = [0.0, 1.0, 2.0]
    return s


def test_good_bag_passes():
    assert problems(good()) == []


def test_missing_topic():
    s = good()
    del s['/detections']
    assert problems(s) == ['/detections: missing']


def test_slow_color():
    s = good()
    s['/camera/color/image_raw/compressed'] = stream(8, 5)
    assert any('8.0 Hz < 10 Hz' in p for p in problems(s))


def test_gap():
    s = good()
    s['/odom'] = stream(50, 2) + stream(50, 2, start=3.0)
    assert any(p.startswith('/odom: gap of 1.02') for p in problems(s))


def test_quiet_cmd_vel_is_fine():
    s = good()
    s['/cmd_vel'] = [0.0, 4.0]
    assert problems(s) == []
