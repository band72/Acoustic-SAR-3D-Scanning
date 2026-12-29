"""RTK receiver: Septentrio SBF blocks to the position and heading of the vehicle origin.

Layout from Septentrio's firmware reference guide 4.14, chapter 4: PVTGeodetic (block 4007) and AttEuler (5938).
Only fixed solutions are used. A "float" one can be tens of centimetres off.
"""

from __future__ import annotations

import binascii
import collections
import dataclasses
import logging
import math
import statistics
import struct
from collections.abc import Iterator

from .clock import PulseClock
from .raw import Chunk
from .settings import Rtk

log = logging.getLogger(__name__)
SYNC, HEADER = b"$@", struct.Struct("<2sHHHIH")  # sync, CRC, block, length, time of week (ms), week
PVT, ATTITUDE = 4007, 5938
PVT_BODY = struct.Struct("<BBddd")  # mode, error, latitude, longitude, height
ATTITUDE_BODY = struct.Struct("<BBHHfff")  # satellites, error, mode, reserved, heading, pitch, roll
WEEK = 604800
KINDS = {1: "stand-alone", 2: "differential", 4: "fixed", 5: "float", 6: "SBAS", 7: "fixed", 8: "float", 10: "PPP"}


@dataclasses.dataclass(frozen=True, slots=True)
class Fix:
    """What the receiver said about one moment."""

    t: float  # when it arrived, on this computer's clock
    gps: float  # the moment it describes: seconds of GPS time
    kind: str  # "fixed", "float", ... or "none"
    pose: tuple[float, float, float] | None  # east, north (m) and heading (rad) of the vehicle origin
    origin: tuple[float, float, float] | None = None  # of the map: latitude and longitude (rad), height (m)


def blocks(data: bytearray) -> Iterator[tuple[int, float, bytes]]:
    """Take whole SBF blocks out of data: number, GPS time and body. Anything else is skipped."""
    while (at := data.find(SYNC)) >= 0:
        del data[:at]
        if len(data) < HEADER.size:
            return
        _, crc, block, length, tow, week = HEADER.unpack_from(data)
        if length < HEADER.size or length % 4 or length > 8192:
            del data[:2]
            continue
        if len(data) < length:
            return
        if binascii.crc_hqx(bytes(data[4:length]), 0) != crc:
            del data[:2]
            continue
        body = bytes(data[HEADER.size : length])
        del data[:length]
        if tow != 0xFFFFFFFF and week != 0xFFFF:
            yield block & 0x1FFF, week * WEEK + tow / 1000, body
    del data[:-1]


def to_ecef(lat: float, lon: float, height: float) -> tuple[float, float, float]:
    """WGS84 latitude and longitude (rad) and height (m) to earth-centred coordinates."""
    a, e2 = 6378137.0, 6.69437999014e-3
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return (
        (n + height) * math.cos(lat) * math.cos(lon),
        (n + height) * math.cos(lat) * math.sin(lon),
        (n * (1 - e2) + height) * math.sin(lat),
    )


class RtkDecoder:
    def __init__(self, cfg: Rtk) -> None:
        self.cfg = cfg
        self.origin: tuple[float, float, float] | None = None  # rad, rad, m
        if any(cfg.origin):
            self.origin = math.radians(cfg.origin[0]), math.radians(cfg.origin[1]), cfg.origin[2]
        self._data = bytearray()
        self._gps = 0.0
        self._pvt: tuple[int, tuple[float, float, float]] | None = None
        self._attitude: tuple[bool, float, float] | None = None

    def feed(self, c: Chunk) -> Iterator[Fix]:
        self._data += c.data
        for block, gps, body in blocks(self._data):
            if block not in (PVT, ATTITUDE):
                continue
            if gps != self._gps:  # a new moment: pass on the last one, even if a part of it never came
                if self._pvt or self._attitude:
                    yield self._fix(c.t)
                self._gps = gps
            if block == PVT and len(body) >= PVT_BODY.size:
                mode, error, lat, lon, height = PVT_BODY.unpack_from(body)
                self._pvt = 0 if error else mode & 15, (lat, lon, height)
            elif block == ATTITUDE and len(body) >= ATTITUDE_BODY.size:
                _, error, mode, _, heading, pitch, _ = ATTITUDE_BODY.unpack_from(body)
                sure = mode in (2, 4) and not error & 3 and heading > -1e9 and pitch > -1e9
                self._attitude = sure, heading, pitch
            if self._pvt and self._attitude:
                yield self._fix(c.t)

    def _fix(self, t: float) -> Fix:
        kind, place = self._pvt or (0, (0.0, 0.0, 0.0))
        sure, heading, pitch = self._attitude or (False, 0.0, 0.0)
        self._pvt = self._attitude = None
        name = KINDS.get(kind, "none")
        if name == "fixed" and not sure:
            name = "fixed, no heading"
        pose = self._pose(place, heading, pitch) if name == "fixed" else None
        return Fix(t, self._gps, name, pose, self.origin)

    def _pose(self, place: tuple[float, float, float], heading: float, pitch: float) -> tuple[float, float, float]:
        if self.origin is None:
            self.origin = place
            log.info("Map origin: %.9f, %.9f, %.3f m", math.degrees(place[0]), math.degrees(place[1]), place[2])
        lat, lon, _ = self.origin
        d = [p - q for p, q in zip(to_ecef(*place), to_ecef(*self.origin), strict=True)]
        east = -math.sin(lon) * d[0] + math.cos(lon) * d[1]
        north = -math.sin(lat) * (math.cos(lon) * d[0] + math.sin(lon) * d[1]) + math.cos(lat) * d[2]
        # Headings run clockwise from north; ours run counterclockwise from east
        h = math.radians(90 - heading + self.cfg.heading_offset_deg)
        # Nose up, an antenna on the roof moves back
        tilt, up = math.radians(pitch), self.cfg.antenna_up_cm / 100
        ahead = self.cfg.antenna_ahead_cm / 100 * math.cos(tilt) - up * math.sin(tilt)
        left = self.cfg.antenna_left_cm / 100
        x = east - ahead * math.cos(h) + left * math.sin(h)
        y = north - ahead * math.sin(h) - left * math.cos(h)
        return x, y, math.atan2(math.sin(h), math.cos(h))


class GpsLabel:
    """Finds which GPS second belongs to pulse 0.

    Pulse seconds and GPS seconds start together, so the difference is a whole number. A fix arrives 0 to 0.8 s
    after the moment it describes, and that is enough to know which one.
    """

    def __init__(self) -> None:
        self.start: int | None = None
        self.late = 0.0  # how long fixes take to arrive, s
        self._seen: collections.deque[float] = collections.deque(maxlen=41)

    def add(self, fix: Fix, clock: PulseClock) -> None:
        at = clock.number(fix.t)
        if at is None:
            return
        self._seen.append(fix.gps - at / clock.rate)
        if len(self._seen) < 5:
            return
        middle = statistics.median(self._seen)
        start = round(middle + 0.3)
        self.late = start - middle
        if start != self.start:
            if self.start is not None:
                log.warning("RTK: GPS time moved by %+d s against the pulses", start - self.start)
            self.start = start

    def pulse(self, fix: Fix, rate: int) -> float | None:
        return None if self.start is None else (fix.gps - self.start) * rate
