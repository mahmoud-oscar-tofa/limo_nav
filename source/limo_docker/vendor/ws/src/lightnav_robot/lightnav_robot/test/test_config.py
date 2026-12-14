import os

import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_limo_limits_are_the_fixed_values():
    with open(os.path.join(HERE, 'config', 'vln_mpc_limo.yaml')) as f:
        p = yaml.safe_load(f)['vln_mpc']['ros__parameters']
    assert (p['objnav_v_max'], p['w_max'], p['a_max_v'], p['a_max_w']) == (0.3, 1.0, 0.5, 1.5)
    assert p['track_v_max'] <= 0.3
    assert p['odom_topic'] == '/odom'
