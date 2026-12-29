"""Poses in the plane. A pose is [x, y, heading] in metres and radians; x points forward and y to the left.

Every function accepts one pose, shape (3,), or many, shape (..., 3).
"""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]


def wrap(angle: Array | float) -> Array:
    """The same angle, between -pi and pi."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def mul(a: Array, b: Array) -> Array:
    """Move b, given in the frame of a, into the frame that a is given in."""
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack(
        [
            a[..., 0] + c * b[..., 0] - s * b[..., 1],
            a[..., 1] + s * b[..., 0] + c * b[..., 1],
            wrap(a[..., 2] + b[..., 2]),
        ],
        axis=-1,
    )


def exp(u: Array) -> Array:
    """The pose reached by a steady motion [forward, left, turn] along an arc."""
    w = u[..., 2]
    small = np.abs(w) < 1e-9
    safe = np.where(small, 1.0, w)
    a = np.where(small, 1.0, np.sin(safe) / safe)
    b = np.where(small, 0.0, (1 - np.cos(safe)) / safe)
    return np.stack([a * u[..., 0] - b * u[..., 1], b * u[..., 0] + a * u[..., 1], w], axis=-1)


def robust_weight(miss: Array | float, width: Array | float) -> Array:
    """Geman-McClure: close to 1 for a small miss, close to 0 for one much larger than width."""
    q = 1 + np.square(miss) / np.square(width)
    return np.asarray(1 / (q * q))
