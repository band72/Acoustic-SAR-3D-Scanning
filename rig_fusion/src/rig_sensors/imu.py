"""IMU: turn rate from an ICM-42688-P. Register values are from TDK's data sheet DS-000347."""

from __future__ import annotations

import collections
import dataclasses
import math
import struct
from collections.abc import Iterator

from .raw import Chunk
from .settings import Imu

READING = struct.Struct(">7h")  # temperature, acceleration x y z, turn rate x y z
FIRST = 0x1D  # register of the temperature; the others follow it
WHO, IDENTITY = 0x75, 0x47
RESET = (0x11, 0x01)
# Gyro +-250 deg/s and accelerometer +-4 g, both 1000 a second with a 50 Hz filter; then switch both on
SETUP = ((0x4F, 0x66), (0x50, 0x46), (0x52, 0x66), (0x4E, 0x0F))
PER_DEG_S, PER_G = 131.0, 8192.0
INVALID = -32768


@dataclasses.dataclass(frozen=True, slots=True)
class Turn:
    t: float
    rate: float  # rad/s, counterclockwise seen from above
    gyro: tuple[float, float, float]  # deg/s, the chip's axes
    accel: tuple[float, float, float]  # g


class ImuDecoder:
    def __init__(self, cfg: Imu) -> None:
        size = math.hypot(*cfg.up)
        self._up = [u / size for u in cfg.up]
        self.bad = 0

    def feed(self, c: Chunk) -> Iterator[Turn]:
        _, ax, ay, az, gx, gy, gz = READING.unpack(c.data)
        if INVALID in (ax, ay, az, gx, gy, gz):
            self.bad += 1
            return
        gyro = gx / PER_DEG_S, gy / PER_DEG_S, gz / PER_DEG_S
        rate = math.radians(sum(g * u for g, u in zip(gyro, self._up, strict=True)))
        yield Turn(c.t, rate, gyro, (ax / PER_G, ay / PER_G, az / PER_G))


class TurnRates:
    """The average turn rate around a pulse, from half an interval before it to half an interval after.

    Averages keep the total angle right: added up over a drive, they give the same turn as all the readings.
    """

    LONGEST = 0.3  # s: a longer hole in the readings is not bridged

    def __init__(self) -> None:
        self._seen: collections.deque[tuple[float, float]] = collections.deque()

    def add(self, number: float, rate: float) -> None:
        if not self._seen or number > self._seen[-1][0]:
            self._seen.append((number, rate))

    def at(self, pulse: int, pulses_per_second: int) -> float | None:
        a, b = pulse - 0.5, pulse + 0.5
        while len(self._seen) > 1 and self._seen[1][0] <= a:
            self._seen.popleft()
        total, p = 0.0, None
        if not self._seen or self._seen[0][0] > a:
            return None
        for q in self._seen:
            if p is not None:
                if q[0] - p[0] > self.LONGEST * pulses_per_second:
                    return None
                lo, hi = max(a, p[0]), min(b, q[0])
                slope = (q[1] - p[1]) / (q[0] - p[0])
                total += (hi - lo) * (p[1] + slope * ((lo + hi) / 2 - p[0]))
            if q[0] >= b:
                return total
            p = q
        return None
