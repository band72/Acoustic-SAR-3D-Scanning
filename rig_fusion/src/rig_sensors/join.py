"""Joins the sensors' readings to frames of the rig-log format: everything that belongs to one pulse on one line."""

from __future__ import annotations

import collections
import json
import logging
import math
from typing import Any

from .clock import Pairer, PulseClock, Tick
from .imu import Turn, TurnRates
from .rtk import Fix, GpsLabel
from .settings import Settings

log = logging.getLogger(__name__)
PATIENCE = 0.6  # s to wait for a sensor that has fallen behind


class Joiner:
    """Give it readings in any order, as long as each sensor's own come in order. It gives back lines of the log."""

    def __init__(self, s: Settings, simulated: bool = False) -> None:
        self.s, self.rate, self.simulated = s, s.clock.rate_hz, simulated
        self.clock, self.label, self.turns = PulseClock(self.rate), GpsLabel(), TurnRates()
        self.pairs = {n: Pairer(n.capitalize()) for n in ("radar", "camera")}
        self.origin: tuple[float, float, float] | None = None
        self.frames = self.holes = 0
        self.with_rtk = 0
        self._gap = 0  # frames lost since the last whole one
        self._next: int | None = None
        self._mark = {n: -math.inf for n in s.sensors if n != "clock"}  # up to which pulse each sensor has reported
        self._found: dict[str, dict[int, Any]] = {n: {} for n in ("rtk", "radar", "camera")}
        self._early: collections.deque[Fix] = collections.deque(maxlen=100)

    def add(self, sensor: str, reading: Any) -> None:
        if isinstance(reading, Tick):
            self.clock.feed(reading)
        elif isinstance(reading, Turn):
            at = self.clock.number(reading.t)
            if at is not None:
                self.turns.add(at, reading.rate)
                self._mark["imu"] = at - 0.5
        elif isinstance(reading, Fix):
            self.label.add(reading, self.clock)
            self.origin = reading.origin
            self._early.append(reading)
            while self._early and self.label.start is not None:
                fix = self._early.popleft()
                at = self.label.pulse(fix, self.rate)
                assert at is not None
                self._mark["rtk"] = max(self._mark["rtk"], at)
                if fix.pose and abs(at - round(at)) < 0.02:  # fixes between two pulses are not needed
                    self._keep("rtk", round(at), fix.pose)
        else:
            pulse = self.pairs[sensor].pulse(self.clock, reading.t, reading.count)
            if pulse is not None:
                self._mark[sensor] = pulse
                self._keep(sensor, pulse, reading)

    @property
    def started(self) -> bool:
        """There was a fixed RTK position to start from."""
        return self._next is not None

    def _keep(self, sensor: str, pulse: int, value: Any) -> None:
        if self._next is None or pulse >= self._next:
            self._found[sensor][pulse] = value

    def lines(self, now: float | None = None, last: bool = False) -> list[str]:
        """The frames that are complete. now: also those that have waited too long. last: everything that is left."""
        out: list[str] = []
        if self._next is None:
            if not self._found["rtk"]:  # the path starts at the first good RTK position
                return out
            self._next = min(self._found["rtk"])
            out.append(self._header())
        ready = min(self._mark.values())
        if now is not None and (at := self.clock.number(now)) is not None:
            ready = max(ready, at - PATIENCE * self.rate)
        if last:
            ready = max((max(d) for d in self._found.values() if d), default=-math.inf)
        while self._next <= ready:
            line = self._frame(self._next)
            if line:  # a drive goes from its first whole frame to its last one
                self.holes += self._gap
                self._gap = 0
                out.append(line)
            elif self.frames:
                self._gap += 1
            self._next += 1
        return out

    def _header(self) -> str:
        head: dict[str, Any] = {"type": "header", "format": "rig-log", "version": 1, "dt": 1 / self.rate, "start": None}
        head["gps_pulses"] = True
        if self.simulated:
            head["simulated"] = True
        if self.origin:
            lat, lon, height = self.origin
            head["origin"] = [round(math.degrees(lat), 9), round(math.degrees(lon), 9), round(height, 4)]
        return json.dumps(head, separators=(",", ":"))

    def _frame(self, pulse: int) -> str | None:
        got = {n: d.pop(pulse, None) for n, d in self._found.items()}
        gyro = self.turns.at(pulse, self.rate)
        if gyro is None:  # without a turn rate the frame counts as lost, and the solver bridges it
            return None
        self.frames += 1
        self.with_rtk += got["rtk"] is not None
        radar, camera = got["radar"], got["camera"]
        frame = {
            "type": "frame",
            "seq": pulse,
            "t": round(pulse / self.rate, 6),
            "gyro": round(gyro, 7),
            "rtk": [round(v, 6) for v in got["rtk"]] if got["rtk"] else None,
            "radar": [[round(r, 3), round(a, 5), round(v, 3)] for r, a, v in radar.points.tolist()] if radar else [],
            "camera": [[i, round(b, 6)] for i, b in zip(camera.ids, camera.bearings.tolist(), strict=True)]
            if camera
            else [],
        }
        return json.dumps(frame, separators=(",", ":"))
