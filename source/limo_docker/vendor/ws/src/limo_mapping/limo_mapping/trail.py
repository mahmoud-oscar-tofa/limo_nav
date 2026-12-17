"""The track the robot has driven: floor it is known to fit through (pure Python, no ROS).

When a goal fails (stuck in front of a chair, no plan from here), the robot backs along this track to the
latest junction, a place where the track crosses or touches an earlier part of itself, and tries again from
there: Nav2 then plans from another spot and often finds another way. A second failure: back to the junction
before that. Without junctions: back 1 m, then 2 m, of its own track.

Poses are (x, y, yaw) in the map frame. A jump of more than `jump` m between two samples (the map was
corrected under the robot) starts the track over: the old one no longer lies where the robot drove.
"""
import math


class Trail:
    def __init__(self, spacing=0.15, cross=0.35, gone=1.0, jump=0.8, longest=400):
        self.spacing = spacing      # m between samples
        self.cross = cross          # m: an earlier sample this close makes a junction
        self.gone = gone            # m of track that must lie between the two (not just the last steps)
        self.jump = jump
        self.longest = longest      # samples kept (60 m at 0.15 m)
        self.points = []            # (x, y, yaw)
        self.along = []             # m driven up to each sample

    def add(self, pose):
        if self.points:
            d = math.dist(pose[:2], self.points[-1][:2])
            if d > self.jump:
                self.clear()
            elif d < self.spacing:
                return
        self.along.append(self.along[-1] + math.dist(pose[:2], self.points[-1][:2]) if self.points else 0.0)
        self.points.append(tuple(pose))
        if len(self.points) > self.longest:
            del self.points[0], self.along[0]

    def clear(self):
        self.points, self.along = [], []

    def junctions(self):
        """Indices of the samples where the track meets an earlier part of itself, the latest first."""
        found = []
        for i in range(len(self.points) - 1, 0, -1):
            x, y = self.points[i][:2]
            if any(self.along[i] - self.along[j] >= self.gone and
                   math.hypot(x - self.points[j][0], y - self.points[j][1]) <= self.cross for j in range(i)):
                if not found or self.along[found[-1]] - self.along[i] > self.cross:     # one per crossing
                    found.append(i)
        return found

    def back_to(self, attempt, least=0.5, most=4.0):
        """Index of the place to back up to on the attempt-th try (1, 2, ...): the attempt-th junction at least
        least m back along the track (and at most most m), else attempt m back. None: not enough track."""
        if len(self.points) < 2:
            return None
        end = self.along[-1]
        far_enough = [i for i in self.junctions() if least <= end - self.along[i] <= most]
        if len(far_enough) >= attempt:
            return far_enough[attempt - 1]
        want = end - min(float(attempt), most)
        if want < 0 or end - want < least:
            return None
        return min(range(len(self.points)), key=lambda i: abs(self.along[i] - want))

    def route(self, index):
        """The track from the end back to index (the robot backs along it, facing as it drove there)."""
        return self.points[index:][::-1]

    def cut(self, index):
        """The robot is back at index: the track after it is behind it now."""
        del self.points[index + 1:], self.along[index + 1:]
