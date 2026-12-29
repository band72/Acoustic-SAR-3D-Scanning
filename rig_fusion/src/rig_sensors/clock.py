"""Time. The timing board starts every scan and picture with a pulse, locked to the pulse per second from GPS.

It reports each pulse as a line: "S,number,microseconds" for a GPS second and "T,number,microseconds" for a trigger,
on its own microsecond counter. From that, any time on this computer's clock can be turned into a pulse number:
whole numbers are pulses, and number / rate is a time in seconds that has the accuracy of GPS.
"""

from __future__ import annotations

import bisect
import collections
import dataclasses
import logging
from collections.abc import Iterator

from .raw import Chunk

log = logging.getLogger(__name__)
STALE = 2.5  # s without a GPS second before the clock is no longer trusted


@dataclasses.dataclass(frozen=True, slots=True)
class Tick:
    t: float  # when the line arrived
    second: bool  # a GPS second, not a trigger
    board: float  # the board's own time, s


class ClockDecoder:
    """Bytes from the timing board to ticks."""

    def __init__(self) -> None:
        self._rest = b""
        self.bad = 0

    def feed(self, c: Chunk) -> Iterator[Tick]:
        *lines, self._rest = (self._rest + c.data).split(b"\n")
        self._rest = self._rest[-200:]
        for line in lines:
            part = line.strip().split(b",")
            if len(part) == 3 and part[0] in (b"S", b"T") and part[1].isdigit() and part[2].isdigit():
                yield Tick(c.t, part[0] == b"S", int(part[2]) / 1e6)
            elif line.strip() and not line.startswith(b"#"):
                self.bad += 1


class PulseClock:
    """Turns this computer's time into pulse numbers."""

    def __init__(self, rate: int) -> None:
        self.rate = rate
        self.triggers = 0
        self.last: float | None = None  # arrival of the newest trigger
        self._times: list[float] = []  # for each GPS second: when it was, on this computer's clock
        self._numbers: list[int] = []  # and its pulse number
        self._board = 0.0
        self._recent: collections.deque[float] = collections.deque(maxlen=20 * (rate + 1))

    def feed(self, tick: Tick) -> None:
        if self._times and tick.board < self._board - 1:  # the board restarted, so its numbers mean nothing now
            raise ClockRestarted("The timing board restarted")
        # Lines can arrive late but never early, so the smallest difference is closest to the truth
        self._recent.append(tick.t - tick.board)
        if not tick.second:
            self.triggers += 1
            self.last = tick.t
            return
        passed = max(1, round(tick.board - self._board)) if self._times else 0
        self._board = tick.board
        self._times.append(tick.board + min(self._recent))
        self._numbers.append(self._numbers[-1] + passed * self.rate if self._numbers else 0)

    def number(self, t: float) -> float | None:
        """The pulse number at time t, with a fraction between pulses. None if no GPS second is near."""
        i = max(0, bisect.bisect_right(self._times, t) - 1)
        if not self._times or not -STALE < t - self._times[i] < STALE:
            return None
        return self._numbers[i] + (t - self._times[i]) * self.rate


class ClockRestarted(RuntimeError):
    pass


class Pairer:
    """Finds the pulse that started a scan or a picture, and drops those that do not add up.

    A scan arrives up to three quarters of a pulse interval after its pulse, so its time gives a number. Its own
    count must agree with that. After a missed trigger every count is off by one: scans are then dropped until
    three in a row agree on the new difference. A dropped scan costs little, one at the wrong place costs a lot.
    """

    def __init__(self, name: str) -> None:
        self.name = name
        self.dropped = self.slips = 0
        self._shift: int | None = None
        self._other = (0, 0)  # another difference, and how often in a row it came up

    def pulse(self, clock: PulseClock, t: float, count: int) -> int | None:
        at = clock.number(t)
        if at is None:
            self.dropped += 1
            return None
        number = round(at - 0.25)
        shift = number - count
        if self._shift is None or shift == self._shift:
            self._shift, self._other = shift, (0, 0)
            return number
        times = self._other[1] + 1 if self._other[0] == shift else 1
        self._other = shift, times
        if times < 3:
            self.dropped += 1
            return None
        self.slips += 1
        log.warning("%s: %+d scans against the pulses, paired again", self.name, shift - self._shift)
        self._shift, self._other = shift, (0, 0)
        return number
