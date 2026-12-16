"""A record of one run (mapping, finding an object, leading someone to it), for the page's Results (no ROS).

Each run is one JSON file in <data>/results/runs/<date>_<time>_<kind>.json:

    kind        mapping | find | lead | goto
    target      what it looked for or drove to; the mode for mapping
    start       local time it began (ISO)
    duration_s  until it ended
    result      COMPLETE, TIME LIMIT (mapping); FOUND, ARRIVED, FAILED, CANCELLED (missions)
    reason      why it failed, or ''
    distance_m  driven, from the poses
    events      [[t, name], ...]: the states it went through (t: s since the start)
    samples     [[t, x, y, value], ...] once a second: value is the known area (m2) when mapping, the
                person's distance (m, null: not seen) when leading, else null
    extra       anything else: goals, area, the place where the object was found, waits for the person
"""
import json
import math
import os
import time


def folder():
    """Where the runs go: $LIMO_DATA/results/runs (the simulation), else /data/results/runs (the robot)."""
    return os.path.join(os.environ.get('LIMO_DATA', '/data'), 'results', 'runs')


class RunLog:
    def __init__(self, kind, target='', clock=time.monotonic):
        self.kind, self.target, self.clock = kind, target, clock
        self.t0 = clock()
        self.start = time.strftime('%Y-%m-%dT%H:%M:%S')
        self.events, self.samples = [], []
        self.distance = 0.0
        self.last_xy = None
        self.last_sample = -math.inf

    def t(self):
        return round(self.clock() - self.t0, 2)

    def event(self, name):
        self.events.append([self.t(), name])

    def sample(self, x, y, value=None, every=1.0):
        """Once per `every` s at most. The distance driven counts every call. value may be a function: it is
        only called when a sample is taken (the known area is not free to work out)."""
        if self.last_xy is not None:
            step = math.dist(self.last_xy, (x, y))
            if step < 1.0:                     # a jump of the map (relocalized, carried) is no driving
                self.distance += step
        self.last_xy = (x, y)
        t = self.t()
        if t - self.last_sample >= every:
            self.last_sample = t
            value = value() if callable(value) else value
            self.samples.append([t, round(x, 3), round(y, 3), None if value is None else round(value, 3)])

    def finish(self, result, reason='', **extra):
        return {'kind': self.kind, 'target': self.target, 'start': self.start, 'duration_s': self.t(),
                'result': result, 'reason': reason, 'distance_m': round(self.distance, 2),
                'events': self.events, 'samples': self.samples, 'extra': extra}


def save(data, where=None):
    """Write a finished run; returns its path, or None when there is nowhere to write (a test)."""
    where = where or folder()
    name = f"{data['start'].replace('-', '').replace(':', '').replace('T', '_')}_{data['kind']}.json"
    try:
        os.makedirs(where, exist_ok=True)
        path = os.path.join(where, name)
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(data, f)
        os.replace(tmp, path)
        return path
    except OSError:
        return None
