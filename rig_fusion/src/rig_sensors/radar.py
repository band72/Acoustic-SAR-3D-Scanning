"""Radar: raw AWR2243 samples from a DCA1000 capture card to points with distance, direction and speed.

Transmitters TX1 and TX3 take turns. Together with the four receivers they act like a row of eight receivers half a
wavelength apart. Sample order: TI SWRA581, figure 9 (four lanes): I of all receivers, then Q of all receivers.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Iterator

import numpy as np
from numpy.typing import NDArray
from scipy import fft

from rig_fusion.geometry import Array

from .raw import Chunk
from .settings import Radar

C = 299_792_458.0 / 1.0003  # m/s in air
SLOPE_STEP = 3.6e9 * 900 / 2**26 * 1e6  # Hz/s; the chip rounds the slope to this step
RX, TX = 4, 2
ANGLES = 128  # directions looked at before refining between them
SECOND_DB = 10.0  # a second object at the same distance and speed may be this much weaker
MOST_LOST = 0.05  # a scan with a larger share missing is not used


@dataclasses.dataclass(frozen=True, slots=True)
class Profile:
    """The numbers that follow from the chirp settings."""

    samples: int
    loops: int
    rate: float  # samples per second
    slope: float  # Hz/s, as the chip applies it
    chirp: float  # s from one chirp to the next
    wave: float  # m, wavelength at the middle of the samples

    @classmethod
    def of(cls, r: Radar) -> Profile:
        slope = round(r.slope_mhz_us * 1e12 / SLOPE_STEP) * SLOPE_STEP
        middle = r.start_ghz * 1e9 + slope * (r.adc_start_us * 1e-6 + r.samples / r.sample_ksps / 2e3)
        return cls(r.samples, r.loops, r.sample_ksps * 1e3, slope, (r.idle_us + r.ramp_end_us) * 1e-6, C / middle)

    @property
    def frame_bytes(self) -> int:
        return self.loops * TX * self.samples * RX * 2 * 2

    @property
    def range_step(self) -> float:
        return self.rate * C / (2 * self.slope * self.samples)

    @property
    def farthest(self) -> float:
        return self.range_step * self.samples

    @property
    def speed_step(self) -> float:
        return self.wave / (2 * self.loops * TX * self.chirp)

    @property
    def fastest(self) -> float:
        """Speeds beyond this wrap round and look like others."""
        return self.speed_step * self.loops / 2


@dataclasses.dataclass(frozen=True, slots=True)
class Scan:
    t: float
    count: int
    lost: float
    points: Array  # (points, 3): distance m, direction rad, Doppler m/s, as in the log format


def _peak(a: Array, b: Array, c: Array) -> Array:
    """Where the top of a parabola through three neighbouring values lies, from -0.5 to 0.5 steps."""
    bend = a - 2 * b + c
    return np.clip(np.where(bend < 0, 0.5 * (a - c) / np.where(bend < 0, bend, -1), 0.0), -0.5, 0.5)


class RadarDecoder:
    def __init__(self, cfg: Radar) -> None:
        self.cfg, self.p = cfg, Profile.of(cfg)
        # Blackman windows: a strong echo must not raise false points beside it
        self._range = np.blackman(self.p.samples).astype(np.float32)[None, :, None]
        self._doppler = np.blackman(self.p.loops).astype(np.float32)[:, None, None]
        self._taper = np.hamming(RX * TX).astype(np.float32)
        self.unused = 0

    def feed(self, c: Chunk) -> Iterator[Scan]:
        points = np.zeros((0, 3))
        if len(c.data) == self.p.frame_bytes and c.lost <= MOST_LOST:
            points = self.points(np.frombuffer(c.data, "<i2"))
        else:
            self.unused += 1
        yield Scan(c.t, c.count, c.lost, points)

    def spectrum(self, raw: NDArray[np.int16]) -> NDArray[np.complex64]:
        """(Doppler, distance, transmitter and receiver), with no motion in the middle row."""
        p = self.p
        x = raw.reshape(p.loops * TX, p.samples, 2, RX).astype(np.float32)
        i, q = (1, 0) if self.cfg.iq_swapped else (0, 1)
        z = np.empty((p.loops * TX, p.samples, RX), np.complex64)
        z.real, z.imag = x[:, :, i], x[:, :, q]
        near = fft.fft(z * self._range, axis=1, overwrite_x=True)
        rows = near.reshape(p.loops, TX, p.samples, RX).transpose(0, 2, 1, 3).reshape(p.loops, p.samples, TX * RX)
        return fft.fftshift(fft.fft(rows * self._doppler, axis=0, overwrite_x=True), axes=0)

    def points(self, raw: NDArray[np.int16]) -> Array:
        p, cfg = self.p, self.cfg
        cube = self.spectrum(raw)
        db: Array = 10 * np.log10((cube.real**2 + cube.imag**2).sum(axis=2, dtype=np.float64) + 1e-3)
        first = max(2, math.ceil((cfg.near_cm + cfg.range_offset_cm) / 100 / p.range_step))
        # An echo is a point higher than its eight neighbours that stands out from the noise at its distance
        noise = np.median(db, axis=0)
        inner = db[:, first:-2]
        top = inner > noise[first:-2] + cfg.threshold_db
        for dv, dr in ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)):
            top &= inner >= np.roll(db, (dv, dr), (0, 1))[:, first:-2]
        v, r = np.nonzero(top)
        r = r + first
        if not len(v):
            return np.zeros((0, 3))
        keep = np.argsort(-(db[v, r] - noise[r]), kind="stable")[: cfg.most_points]
        v, r = v[keep], r[keep]
        here = db[v, r]
        n = p.loops
        speed = v - n // 2 + _peak(db[v - 1, r], here, db[(v + 1) % n, r])
        speed = (speed + n / 2) % n - n / 2
        doppler = speed * p.speed_step  # positive when the distance grows
        far = (r + _peak(db[v, r - 1], here, db[v, r + 1])) * p.range_step
        far = far - doppler * C / (p.wave * p.slope)  # motion shifts the tone that measures distance
        # The second transmitter fires one chirp later: take out the phase that the motion added meanwhile
        z = cube[v, r].copy()
        z[:, RX:] *= np.exp(-2j * np.pi * speed / (n * TX))[:, None].astype(np.complex64)
        which, direction = self._directions(z)
        far = far[which] - cfg.range_offset_cm / 100
        out = np.column_stack([far, direction, doppler[which] * cfg.speed_scale])
        return out[out[:, 0] > 0]

    def _directions(self, z: NDArray[np.complex64]) -> tuple[NDArray[np.int64], Array]:
        """One or two directions per echo. Two walls at both sides of a street often share distance and speed."""
        s = fft.fftshift(fft.fft(z * self._taper, ANGLES, axis=1), axes=1)
        db = 10 * np.log10(s.real**2 + s.imag**2 + 1e-3)
        before, after = np.roll(db, 1, axis=1), np.roll(db, -1, axis=1)
        top = (db > before) & (db >= after) & (db > db.max(axis=1, keepdims=True) - SECOND_DB)
        which, k = np.nonzero(top)
        sine = (k + _peak(before[which, k], db[which, k], after[which, k]) - ANGLES / 2) / (ANGLES / 2)
        # Receiver 1 on the left, seen from behind the radar: the phase then rises along the row for objects on the left
        direction = np.arcsin(np.clip(sine, -1, 1)) * (-1 if self.cfg.mirrored else 1)
        ok = np.abs(sine) < 0.95  # beyond about 70 degrees, left and right run into each other
        return which[ok], direction[ok] + math.radians(self.cfg.turned_left_deg)
