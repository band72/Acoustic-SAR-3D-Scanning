"""What one radar scan says: the forward speed, and which directions hold fixed or moving objects.

Doppler is positive when the distance grows, so a fixed point at direction a reads
-(cos(a) * vx + sin(a) * vy), where (vx, vy) is the velocity of the radar.
"""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from .config import Config
from .geometry import Array

SAME_DIRECTION = 0.02  # rad: a radar point and a camera feature this close count as the same direction
SAME_OBJECT = 1.5  # m: radar points in one direction must agree on the distance this well


def forward_speed(
    radar: Array, turn: float, cfg: Config, near: tuple[float, float] | None
) -> tuple[float, NDArray[np.bool_]] | None:
    """The forward speed most points agree on, and those points. None if fewer than three agree.

    radar has the columns distance, direction and Doppler. near is (speed, limit): speeds farther
    off than that are impossible, however many points vote for them. A big truck can outvote the street.
    """
    if len(radar) < 3:
        return None
    cos, sin, doppler = np.cos(radar[:, 1]), np.sin(radar[:, 1]), radar[:, 2]
    side = turn * cfg.radar_ahead_m
    along = doppler + sin * side
    guess = -along[cos >= 0.3] / cos[cos >= 0.3]
    if near is not None:
        guess = guess[np.abs(guess - near[0]) <= near[1]]
    if not len(guess):
        return None
    agree = np.abs(along + np.outer(guess, cos)) < cfg.vote_tol_ms
    votes = agree.sum(axis=1)
    best = int(votes.argmax())
    if votes[best] < 3:
        return None
    fixed = agree[best]
    c = cos[fixed]
    return float(-(c @ along[fixed]) / (c @ c)), fixed


def look_at_features(radar: Array, fixed: NDArray[np.bool_], bearings: Array, cfg: Config) -> tuple[Array, Array]:
    """For each camera direction: the radar distance there (0 if none to trust), and votes that it is moving."""
    if not len(bearings) or not len(radar):
        return np.zeros(len(bearings)), np.zeros(len(bearings))
    x = cfg.radar_ahead_m + radar[:, 0] * np.cos(radar[:, 1]) - cfg.camera_ahead_m
    y = radar[:, 0] * np.sin(radar[:, 1])
    same = np.abs(np.arctan2(y, x) - bearings[:, None]) < SAME_DIRECTION
    moving = (same * np.where(fixed, -1.0, 1.0)).sum(axis=1)
    still, far = same & fixed, np.hypot(x, y)
    count = still.sum(axis=1)
    spread = np.where(still, far, -np.inf).max(axis=1) - np.where(still, far, np.inf).min(axis=1)
    good = (count > 0) & (spread <= SAME_OBJECT)
    mean = (still * far).sum(axis=1) / np.maximum(count, 1)
    return np.where(good, mean, 0.0), moving
