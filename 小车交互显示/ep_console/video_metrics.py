"""Measure incoming and displayed video frames using a short sliding window."""
from collections import deque


class FrameRate:
    WINDOW = 2.0

    def __init__(self):
        self.stamps = deque(maxlen=180)
        self.first = None

    def append(self, stamp):
        if self.first is None:
            self.first = stamp
        self.stamps.append(stamp)

    def measure(self, now):
        if not self.stamps:
            return None, None
        cutoff = max(now - self.WINDOW, self.first)
        stamps = list(self.stamps)
        recent = sum(stamp > cutoff for stamp in stamps)
        duration = now - cutoff
        rate = recent / duration if duration >= 1 else None
        gap = max(
            (right - left for left, right in zip(stamps, stamps[1:]) if right > cutoff),
            default=0,
        )
        return rate, max(gap, now - stamps[-1])
