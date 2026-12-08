from limo_safety.intervention_logger import active_source, classify, smallest_recent


def test_classify():
    assert classify((0.3, 0.0), (0.3, 0.0)) is None
    assert classify((0.3, 0.0), (0.12, 0.0)) == 'slowdown'
    assert classify((0.3, 0.5), (0.0, 0.0)) == 'stop'
    assert classify((0.0, 0.0), (0.0, 0.0)) is None


def test_ramp_is_not_a_slowdown():
    # input ramps 0.20 -> 0.25 while the output still shows 0.20
    assert classify(smallest_recent([(0.20, 0.0), (0.25, 0.0)]), (0.20, 0.0)) is None


def test_active_source():
    prios = {'teleop': 100, 'vla': 50, 'navigation': 10}
    seen = {'teleop': None, 'vla': 9.8, 'navigation': 9.9}
    assert active_source(seen, prios, 10.0, 0.5) == 'vla'
    assert active_source(seen, prios, 10.6, 0.5) == 'none'
    seen['teleop'] = 10.0
    assert active_source(seen, prios, 10.1, 0.5) == 'teleop'
