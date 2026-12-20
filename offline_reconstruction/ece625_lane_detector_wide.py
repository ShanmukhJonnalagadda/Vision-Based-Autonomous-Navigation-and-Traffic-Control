"""Offline reconstruction of the ECE 625 lane detector. Not robot-validated.

Input: 640 x 480 BGR uint8 frame after marker masking by the v4 wrapper.
Output: signed pixel error (None if invalid), row centers, binary uint8 mask.
No camera, network or motor access. See RECOVERY.md for assumptions.
"""
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

REFERENCE = 425.0
EXPECTED = {320: 380, 340: 391, 350: 397, 360: 403, 370: 409, 400: 425}
RADIUS = 110
HALF_HEIGHT = 4  # Assumed nine-row sampling band


def _dark_mask(frame):
    # Approximate OpenCV's BGR to gray, saturation and value using NumPy.
    b, g, r = frame.astype(np.float32).transpose(2, 0, 1)
    gray = np.rint(0.114 * b + 0.587 * g + 0.299 * r)
    value = np.maximum(np.maximum(b, g), r)
    low = np.minimum(np.minimum(b, g), r)
    saturation = np.rint(255 * (value - low) / np.maximum(value, 1))
    dark = (gray < 80) & ((saturation < 100) | (value < 55))
    # Binary opening with a 3 x 3 square.
    eroded = sliding_window_view(np.pad(dark, 1), (3, 3)).all(axis=(-2, -1))
    opened = sliding_window_view(np.pad(eroded, 1), (3, 3)).any(axis=(-2, -1))
    return opened.astype(np.uint8) * 255


def _center(mask, y, expected):
    left = expected - RADIUS
    strip = mask[y-HALF_HEIGHT:y+HALF_HEIGHT+1, left:expected+RADIUS+1]
    active = (strip > 0).mean(axis=0) >= 0.60
    if active[0] or active[-1]:
        return None
    edges = np.flatnonzero(np.diff(np.r_[False, active, False].astype(int)))
    candidates = [left + (a + b - 1) / 2 for a, b in edges.reshape(-1, 2)
                  if 6 <= b - a <= 100]
    return float(candidates[0]) if len(candidates) == 1 else None


def find_lane(frame):
    """Positive error indicates a path to the right of the reference."""
    if (not isinstance(frame, np.ndarray) or frame.shape != (480, 640, 3)
            or frame.dtype != np.uint8):
        raise ValueError("Expected a 480 x 640 x 3 uint8 BGR image")
    mask = _dark_mask(frame)
    positions = {y: _center(mask, y, x) for y, x in EXPECTED.items()}
    near = positions[400]
    support = [y for y, x in positions.items() if y != 400 and x is not None]
    if near is None or len(support) < 3 or max(support) - min(support) < 20:
        return None, positions, mask
    return near - REFERENCE, positions, mask
