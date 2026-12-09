"""Reduce live stereo jitter while keeping current depth gaps and edges."""
from collections import deque

import numpy as np


MAX_GAP_S = 0.30
MAX_DEPTH_SPREAD_MM = 80


class TemporalDepthFilter:
    """Use a three-frame median on pixels with continuous valid observations."""

    def __init__(self, frames=3):
        if type(frames) is not int or frames not in (1, 3):
            raise ValueError('temporal_frames must be 1 (disabled) or 3')
        self.frames = frames
        self._history = deque(maxlen=3)
        self.reset()

    def reset(self):
        self._history.clear()
        self._last_sequence = None
        self._last_time_s = None
        self._result = None

    def apply(self, depth_mm, sequence, received_monotonic_s):
        """Accept a camera's next uint16 depth image and return filtered millimetres."""
        image = np.asarray(depth_mm)
        if image.ndim != 2 or not np.issubdtype(image.dtype, np.uint16):
            raise ValueError('Temporal filtering requires a two-dimensional uint16 depth image')
        if self.frames == 1:
            return image

        if self._history:
            elapsed_s = received_monotonic_s - self._last_time_s
            if (sequence < self._last_sequence or not 0 <= elapsed_s <= MAX_GAP_S
                    or image.shape != self._history[-1].shape):
                self.reset()
            elif sequence == self._last_sequence:
                return self._result

        self._history.append(image)
        self._last_sequence = sequence
        self._last_time_s = received_monotonic_s
        self._result = image
        if len(self._history) == 3:
            first, previous, current = self._history
            earlier_low = np.minimum(first, previous)
            earlier_high = np.maximum(first, previous)
            low = np.minimum(earlier_low, current)
            high = np.maximum(earlier_high, current)
            consistent = (low != 0) & (high - low <= MAX_DEPTH_SPREAD_MM)
            median = np.clip(current, earlier_low, earlier_high)
            self._result = np.where(consistent, median, current)
        return self._result
