"""When to give up on a Nav2 goal: no ROS, so it can be tested.

Nav2's own progress checker only looks at the last few seconds, and its recoveries then try again,
so a robot that keeps bumping into the same spot (a low obstacle, a narrow door) can go on for
minutes. This looks at the whole goal: it is stuck when the distance still to go (Nav2's feedback)
has not dropped by min_progress within window seconds, or when the goal takes longer than limit.
"""


class Progress:
    def __init__(self, now, window=30.0, min_progress=0.25, limit=180.0):
        self.window, self.min_progress, self.limit = window, min_progress, limit
        self.start = self.mark_time = now
        self.best = None

    def update(self, now, remaining):
        """remaining: Nav2's distance_remaining (m); 0 or None until it has a path."""
        if remaining is None or remaining <= 0.0:
            return
        if self.best is None or remaining < self.best - self.min_progress:
            self.best, self.mark_time = remaining, now
        else:
            self.best = min(self.best, remaining)

    def stuck(self, now):
        """None while it is fine, else why it is not."""
        if now - self.start > self.limit:
            return f'took more than {self.limit:.0f} s'
        if now - self.mark_time > self.window:
            return f'not {self.min_progress:.2f} m closer in {self.window:.0f} s'
        return None
