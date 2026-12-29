"""The log format: one JSON object per line. The same lines come from a file, a pipe or an upload.

First line:  {"type": "header", "format": "rig-log", "version": 1, "dt": 0.1, "start": [x, y, heading] or null,
              "gps_pulses": true}   (optional: the pulses are locked to GPS)
Then:        {"type": "frame", "seq": 0, "t": 0.0, "gyro": rad/s, "rtk": [x, y, heading] or null,
              "radar": [[distance, direction, Doppler], ...], "camera": [[feature number, direction], ...]}

Metres, seconds and radians. x forward, y left, angles counter-clockwise, Doppler positive when moving away.
seq counts the pulses of the timing board, so a lost scan leaves a hole in the numbers.
"""

from __future__ import annotations

import dataclasses
import json
import math
from typing import Any

import numpy as np
from numpy.typing import NDArray

from .geometry import Array

MAX_LINE = 4_000_000  # characters
MAX_POINTS = 5000  # per scan, radar points or camera features


class LogError(ValueError):
    """A line of the log is wrong. The frame it held counts as lost."""


class DriveBroken(LogError):
    """The frames no longer follow on from each other, so the drive ends here."""


@dataclasses.dataclass(frozen=True, slots=True)
class Header:
    dt: float
    start: Array | None = None  # None: take the first RTK fix
    simulated: bool = False
    gps_pulses: bool = False  # the pulses are locked to GPS, so RTK has no clock error worth mentioning


@dataclasses.dataclass(frozen=True, slots=True)
class Frame:
    seq: int
    t: float
    gyro: float
    rtk: Array | None
    radar: Array  # (points, 3)
    ids: NDArray[np.int64]
    bearings: Array


def _number(value: Any, what: str, limit: float = 1e9) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) > limit:
        raise LogError(f"{what} is not a usable number")
    return float(value)


def _pose(value: Any, what: str) -> Array | None:
    if value is None:
        return None
    if not isinstance(value, list) or len(value) != 3:
        raise LogError(f"{what} must be [x, y, heading] or null")
    return np.array([_number(x, what, 1e8) for x in value])


def _table(value: Any, columns: int, what: str) -> Array:
    if not isinstance(value, list) or len(value) > MAX_POINTS:
        raise LogError(f"{what} must be a list of at most {MAX_POINTS} rows")
    if not value:
        return np.zeros((0, columns))
    try:
        out = np.array(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as e:
        raise LogError(f"{what} must hold rows of {columns} numbers") from e
    if out.ndim != 2 or out.shape[-1] != columns or not np.isfinite(out).all():
        raise LogError(f"{what} must hold rows of {columns} numbers")
    return out


def _parse(line: str) -> dict[str, Any]:
    if len(line) > MAX_LINE:
        raise LogError("The line is too long")
    try:
        d = json.loads(line)
    except (ValueError, RecursionError) as e:
        raise LogError("The line is not JSON") from e
    if not isinstance(d, dict):
        raise LogError("The line is not a JSON object")
    return d


def parse_header(line: str) -> Header:
    d = _parse(line)
    if d.get("type") != "header" or d.get("format") != "rig-log":
        raise LogError('The first line must be a "rig-log" header')
    if d.get("version") != 1:
        raise LogError(f"Version {d.get('version')} of the log format is not supported")
    dt = _number(d.get("dt"), "dt")
    if not 0.001 <= dt <= 1:
        raise LogError("dt must be between 0.001 and 1 second")
    return Header(dt, _pose(d.get("start"), "start"), d.get("simulated") is True, d.get("gps_pulses") is True)


def parse_frame(line: str) -> Frame:
    d = _parse(line)
    if d.get("type") != "frame":
        raise LogError("The line is not a frame")
    seq = d.get("seq")
    if isinstance(seq, bool) or not isinstance(seq, int) or not 0 <= seq < 2**53:
        raise LogError("seq must be a whole number, 0 or more")
    radar, camera = _table(d.get("radar"), 3, "radar"), _table(d.get("camera"), 2, "camera")
    if len(radar) and (radar[:, 0] < 0).any():
        raise LogError("A radar distance is below zero")
    if (np.abs(camera[:, 0]) > 2**53).any() or (camera[:, 0] % 1 != 0).any():
        raise LogError("Camera feature numbers must be whole")
    ids = camera[:, 0].astype(np.int64)
    if len(np.unique(ids)) != len(ids):
        raise LogError("A camera feature number appears twice in one frame")
    t, gyro = _number(d.get("t"), "t", 1e12), _number(d.get("gyro"), "gyro", 100)
    return Frame(seq, t, gyro, _pose(d.get("rtk"), "rtk"), radar, ids, camera[:, 1])
