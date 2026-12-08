"""The "target confirmed" rule: the target class with confidence >= min_confidence in at least
`needed` of the last `window` detection frames (fixed values: 0.5, 5 of 10)."""
from collections import deque


def frame_has(detections, target_class, min_confidence):
    """True if a vision_msgs/Detection2DArray contains the target class with enough confidence."""
    for det in detections.detections:
        for result in det.results:
            if result.hypothesis.class_id == target_class and result.hypothesis.score >= min_confidence:
                return True
    return False


class TargetConfirmer:
    def __init__(self, window=10, needed=5, min_confidence=0.5):
        self.frames = deque(maxlen=window)
        self.needed = needed
        self.min_confidence = min_confidence

    def reset(self):
        self.frames.clear()

    def add(self, seen: bool) -> bool:
        """Add one frame; True once the target is confirmed."""
        self.frames.append(seen)
        return self.confirmed

    @property
    def confirmed(self) -> bool:
        return sum(self.frames) >= self.needed
