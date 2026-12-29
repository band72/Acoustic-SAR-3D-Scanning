"""Follows a drive scan by scan, and solves the whole path again at regular intervals."""

from __future__ import annotations

import dataclasses
import logging
import math

import numpy as np
from numpy.typing import NDArray

from . import doppler
from .config import Config
from .frames import DriveBroken, Frame, Header
from .geometry import Array, exp, mul
from .solver import ROUNDS, Drive, SolveError, solve

log = logging.getLogger(__name__)
START_KNOWN = 1e-5  # m and rad: the header gives the starting pose
START_RTK = 1.0  # the first RTK fix is only a first guess
GPS_CLOCK = 0.001  # s: largest likely RTK clock error when the pulses are locked to GPS
START_WINDOW = 0.05  # first pose of a window: solved many times already


@dataclasses.dataclass(frozen=True, slots=True)
class Step:
    """What is known right after one scan. Later readings can still move this pose."""

    seq: int
    t: float
    pose: Array
    speed: float
    sure: bool  # False: too few radar points agreed, so the speed is carried over
    rtk: bool
    features: int  # camera features with a radar distance
    fixed: NDArray[np.bool_]  # radar points on fixed objects
    corrected: bool  # the path before this scan has just been solved again
    lost: int  # scans missing just before this one


class Fusion:
    """Feed it frames in order with add(); call finish() at the end of the drive."""

    def __init__(self, header: Header, cfg: Config) -> None:
        if header.gps_pulses:
            cfg = dataclasses.replace(cfg, rtk_clock_s=min(cfg.rtk_clock_s, GPS_CLOCK))
        self.header, self.cfg, self.dt = header, cfg, header.dt
        self.start_error = START_KNOWN if header.start is not None else START_RTK
        self.hidden = np.zeros(3)
        self.share = 0.0
        self.lost_total = self.waiting = self.late = self.failed = 0
        self._path: list[Array] = []
        self._first: tuple[int, float] | None = None
        self._still = 0
        self._seq = -1
        self._speed: list[float] = []
        self._sure: list[bool] = []
        self._gyro: list[float] = []
        self._lost: list[bool] = []
        self._rtk: list[Array | None] = []
        self._sightings: list[Array] = []  # per scan, one row per feature: piece, scan, bearing, far, moving
        self._open: dict[int, tuple[int, int]] = {}  # feature number: its piece, and the scan where that began
        self._pieces = 0

    def __len__(self) -> int:
        return len(self._path)

    @property
    def path(self) -> Array:
        return np.array(self._path).reshape(-1, 3)

    @property
    def times(self) -> Array:
        return (self._first[1] if self._first else 0.0) + self.dt * np.arange(len(self))

    def add(self, frame: Frame) -> Step | None:
        """Use one frame. Returns None while waiting for a starting position."""
        if self._first is None:
            start = self.header.start if self.header.start is not None else frame.rtk
            if start is None:
                self.waiting += 1
                return None
            self._first, self._seq = (frame.seq, frame.t), frame.seq
            step = self._take(frame, 0)
            self._path.append(np.array(start, float))
            return dataclasses.replace(step, pose=self._path[-1].copy())
        lost = frame.seq - self._seq - 1
        if lost < 0:
            raise DriveBroken(f"Frame {frame.seq} came after frame {self._seq}: the numbers must rise")
        if lost > self.cfg.max_gap_scans:
            raise DriveBroken(
                f"{lost} frames are missing before frame {frame.seq}; at most {self.cfg.max_gap_scans} can be bridged"
            )
        if abs(frame.t - self._first[1] - (frame.seq - self._first[0]) * self.dt) > self.dt / 2:
            self.late += 1
            if self.late == 1:
                log.warning("Frame %d: its time does not match its number. Were pulses or frames lost?", frame.seq)
        before = self._gyro[-1]
        for k in range(1, lost + 1):
            self._fill(before + (frame.gyro - before) * k / (lost + 1))
        self.lost_total += lost
        self._seq = frame.seq
        step = self._take(frame, lost)
        self._move()
        corrected = len(self) % self.cfg.solve_every == 0 and self._solve(self.cfg.live_rounds, self.cfg.window_scans)
        return dataclasses.replace(step, pose=self._path[-1].copy(), corrected=corrected)

    def finish(self) -> None:
        """Solve once more from everything, with all rounds. Raises SolveError if that is impossible."""
        if len(self) > 1:
            self._run(ROUNDS, len(self))

    def _move(self) -> None:
        v = (self._speed[-2] + self._speed[-1]) / 2
        turn = (self._gyro[-2] + self._gyro[-1]) / 2 - self.hidden[0]
        self._path.append(mul(self._path[-1], exp(self.dt * np.array([v, 0.0, turn]))))

    def _fill(self, gyro: float) -> None:
        """Stand in for a lost scan: carry the speed on, and draw a line between the turn rates on both sides."""
        self._still += 1
        self._sightings.append(np.zeros((0, 5)))
        self._store(self._speed[-1], False, gyro, True, None)
        self._move()

    def _store(self, speed: float, sure: bool, gyro: float, lost: bool, rtk: Array | None) -> None:
        self._speed.append(speed)
        self._sure.append(sure)
        self._gyro.append(gyro)
        self._lost.append(lost)
        self._rtk.append(rtk)

    def _take(self, frame: Frame, lost: int) -> Step:
        cfg, near = self.cfg, self._speed_limit(frame.rtk)
        vote = doppler.forward_speed(frame.radar, frame.gyro - self.hidden[0], cfg, near)
        if vote is not None and vote[1].sum() < cfg.vote_min:
            vote = None
        speed, fixed = vote or (near[0] if near else 0.0, np.zeros(len(frame.radar), bool))
        self._still = 0 if vote else self._still + 1
        far, moving = doppler.look_at_features(frame.radar, fixed, frame.bearings, cfg)
        i = len(self._speed)
        pieces = []
        for feature in frame.ids.tolist():
            piece = self._open.get(feature)
            if piece is None or i - piece[1] >= cfg.track_scans:
                piece = self._open[feature] = (self._pieces, i)
                self._pieces += 1
            pieces.append(piece[0])
        scan = np.full(len(pieces), i)
        self._sightings.append(np.column_stack([pieces, scan, frame.bearings, far, moving]).reshape(-1, 5))
        if i % 100 == 0:
            self._open = {f: p for f, p in self._open.items() if i - p[1] < cfg.track_scans}
        self._store(speed, vote is not None, frame.gyro, False, frame.rtk)
        rtk, features = frame.rtk is not None, int((far > 0).sum())
        return Step(frame.seq, frame.t, np.zeros(3), speed, vote is not None, rtk, features, fixed, False, lost)

    def _speed_limit(self, rtk: Array | None) -> tuple[float, float] | None:
        """(speed, limit): from recent RTK fixes, else from the last speed and the hardest braking."""
        speeds: list[float] = []
        i, now = len(self._rtk) - 1, rtk
        while i >= 0 and now is not None and len(speeds) < 7:
            old = self._rtk[i]
            if old is None:
                break
            speeds.append((math.cos(now[2]) * (now[0] - old[0]) + math.sin(now[2]) * (now[1] - old[1])) / self.dt)
            i, now = i - 1, old
        if speeds:  # the middle value ignores the jump at the start of a false fix
            return sorted(speeds)[len(speeds) // 2], 0.8
        if self._speed:
            return self._speed[-1], self.cfg.max_accel_ms2 * self.dt * (1 + self._still)
        return None

    def _solve(self, rounds: int, window: int) -> bool:
        """The quick solve only works near the answer. When many RTK fixes disagree, use every round."""
        try:
            self._run(rounds if self.share > 0.8 else ROUNDS, window)
        except SolveError as e:  # keep driving on the last good path
            self.failed += 1
            log.warning("Live solve skipped at frame %d: %s", self._seq, e)
            return False
        return True

    def _run(self, rounds: int, window: int) -> None:
        a = max(0, len(self) - window)
        seen = np.concatenate(self._sightings[a:])
        none = np.full(3, np.nan)
        drive = Drive(
            speed=np.array(self._speed[a:]),
            sure=np.array(self._sure[a:]),
            gyro=np.array(self._gyro[a:]),
            lost=np.array(self._lost[a:]),
            rtk=np.array([none if z is None else z for z in self._rtk[a:]]),
            piece=seen[:, 0].astype(np.int64),
            frame=seen[:, 1].astype(np.int64) - a,
            bearing=seen[:, 2],
            far=seen[:, 3],
            moving=seen[:, 4],
        )
        known = START_WINDOW if a else self.start_error
        got = solve(np.array(self._path[a:]), drive, self.dt, self.cfg, self.hidden, known, rounds)
        self._path[a:] = list(got.path)
        self.hidden, self.share = got.hidden, got.share
