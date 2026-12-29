"""Looks at a recording: did every sensor deliver, and do the sensors agree on which way is ahead, left and up?

Each comparison needs only a drive with some straight road and some bends, no surveyed points.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from rig_fusion import doppler
from rig_fusion.config import Config
from rig_fusion.geometry import Array, wrap

from .join import Joiner
from .radar import Profile
from .record import MARK, decode_all, join_all
from .settings import Settings

STRAIGHT, BEND = math.radians(2), math.radians(6)  # rad/s
LEAST = 20  # readings a comparison needs


class Checker:
    def __init__(self, got: dict[str, list[Any]], joiner: Joiner, s: Settings, cfg: Config) -> None:
        self.got, self.joiner, self.s, self.cfg = got, joiner, s, cfg
        self.notes: list[str] = []
        self.problems: list[str] = []
        self.advice: dict[str, Any] = {}  # settings that would fit better
        fixes = [f for f in got.get("rtk", []) if f.pose]
        start = joiner.label.start
        self.path = np.zeros((0, 6))  # time s, x, y, heading, speed, turn rate
        if start is not None and len(fixes) > 2 * LEAST:
            t = np.array([f.gps - start for f in fixes])
            p = np.array([f.pose for f in fixes])
            h = np.unwrap(p[:, 2])
            n = max(1, round(0.25 / float(np.median(np.diff(t)))))  # a quarter of a second to each side
            dt = t[2 * n :] - t[: -2 * n]
            dx, dy = (p[2 * n :, :2] - p[: -2 * n, :2]).T
            mid, ok = slice(n, -n), dt < 1
            speed, turn = np.hypot(dx, dy) / dt, (h[2 * n :] - h[: -2 * n]) / dt
            self.course = np.arctan2(dy, dx)[ok]
            self.path = np.column_stack([t[mid], p[mid], speed, turn])[ok]
            self.path[:, 3] = h[mid][ok]

    def at(self, t: Array, column: int) -> Array:
        """From the RTK path at time t. Not a number where RTK had a gap."""
        known = self.path[:, 0]
        if not len(known):
            return np.full(len(t), np.nan)
        near = np.abs(known[np.abs(known[:, None] - t).argmin(axis=0)] - t) < 0.15
        return np.where(near, np.interp(t, known, self.path[:, column]), np.nan)

    def seconds(self, t: float) -> float:
        at = self.joiner.clock.number(t)
        return math.nan if at is None else at / self.joiner.rate

    def run(self) -> None:
        self.clock()
        if self.s.rtk.enabled:
            self.rtk()
        if self.s.imu.enabled:
            self.imu()
        if self.s.radar.enabled:
            self.radar()
        if self.s.camera.enabled:
            self.camera()

    def clock(self) -> None:
        ticks = [k for k in self.got["clock"] if not k.second]
        seconds = [k for k in self.got["clock"] if k.second]
        if len(seconds) < 2:
            self.problems.append("The timing board reported no GPS seconds")
            return
        expected = round((ticks[-1].board - ticks[0].board) * self.s.clock.rate_hz) + 1
        self.notes.append(f"Clock: {len(ticks)} of {expected} pulses, {len(seconds)} GPS seconds")
        if len(ticks) < expected:
            self.problems.append(f"{expected - len(ticks)} pulses are missing. Did the receiver lose its satellites?")
        gaps = np.diff([k.board for k in seconds])
        if (np.abs(gaps - np.rint(gaps)) > 0.001).any():
            self.problems.append("The GPS seconds are not one second apart. Look for noise on the pulse wire")

    def rtk(self) -> None:
        fixes = self.got.get("rtk", [])
        good = sum(f.pose is not None for f in fixes)
        self.notes.append(
            f"RTK: {good} of {len(fixes)} positions fixed, {self.joiner.label.late * 1000:.0f} ms to arrive"
        )
        if not good:
            self.problems.append("RTK was never fixed with a heading. Check the corrections and both antennas")
            return
        if good < 0.8 * len(fixes):
            kinds = {f.kind for f in fixes if not f.pose}
            self.problems.append(
                f"RTK was not usable {1 - good / len(fixes):.0%} of the time ({', '.join(sorted(kinds))})"
            )
        use = (self.path[:, 4] > 3) & (np.abs(self.path[:, 5]) < STRAIGHT)
        if use.sum() < LEAST:
            self.notes.append("  Heading: not compared, there was no straight road above 3 m/s")
            return
        # Driving straight, the vehicle moves the way it points. Our heading grows the other way round
        off = -math.degrees(float(np.median(wrap(self.course[use] - self.path[use, 3]))))
        self.notes.append(f"  Heading: {off:+.2f}° against the direction of travel")
        if abs(off) > 0.3:
            better = (self.s.rtk.heading_offset_deg - off + 180) % 360 - 180
            self.advice["rtk.heading_offset_deg"] = round(better, 2)
            self.problems.append("The RTK heading does not point the way the vehicle drives")

    def imu(self) -> None:
        turns = self.got.get("imu", [])
        if len(turns) < 100:
            self.problems.append("The IMU gave no readings")
            return
        t = np.array([self.seconds(x.t) for x in turns])
        gaps = np.diff([x.t for x in turns])
        self.notes.append(f"IMU: {1 / np.median(gaps):.0f} readings a second, longest gap {gaps.max() * 1000:.0f} ms")
        if gaps.max() > 0.3:
            self.problems.append("The IMU was silent for more than 0.3 s")
        accel = np.median([x.accel for x in turns], axis=0)
        up = np.array(self.s.imu.up) / math.hypot(*self.s.imu.up)
        lean = math.degrees(math.acos(float(np.clip(accel @ up / np.linalg.norm(accel), -1, 1))))
        self.notes.append(f"  Up: {lean:.1f}° from the direction in the settings")
        if lean > 2:
            self.advice["imu.up"] = [round(float(a), 3) + 0.0 for a in accel / np.linalg.norm(accel)]
            self.problems.append("The IMU does not sit the way the settings say")
            return
        rate, known = np.array([x.rate for x in turns]), self.at(t, 5)
        n = max(1, round(0.5 / float(np.median(gaps))))  # RTK's turn rate is an average over half a second
        rate = np.convolve(rate, np.ones(n) / n, "same")
        ok = np.isfinite(known)
        if ok.sum() < 100 or np.ptp(known[ok]) < BEND:
            self.notes.append("  Turn rate: not compared, there was no bend")
            return
        scale, zero = np.polyfit(known[ok], rate[ok], 1)
        self.notes.append(f"  Turn rate: {scale:.3f} times RTK's, {math.degrees(zero):+.2f}°/s when straight")
        if abs(scale - 1) > 0.05:
            self.problems.append(
                "The IMU turns the wrong way: reverse imu.up"
                if scale < 0
                else "The IMU and RTK disagree on the turn rate"
            )

    def radar(self) -> None:
        scans = self.got.get("radar", [])
        if not scans:
            self.problems.append("The radar gave no scans")
            return
        points, lost = np.median([len(x.points) for x in scans]), np.mean([x.lost for x in scans])
        pair = self.joiner.pairs["radar"]
        self.notes.append(
            f"Radar: {len(scans)} scans, {points:.0f} points in a typical one, {lost:.2%} of the data lost"
        )
        self._pairs("radar", "scans", pair)
        if lost > 0.001:
            self.problems.append("Radar data was lost on the network. Raise net.core.rmem_max or packet_delay_us")
        if points < 20:
            self.problems.append("There are few radar points. Try a lower radar.threshold_db")
        t = np.array([self.seconds(x.t) for x in scans])
        speed, turn = self.at(t, 4), self.at(t, 5)
        ratios, sides = [], []
        for x, v, w in zip(scans, speed, turn, strict=True):
            if not v > 3 or not len(x.points):
                continue
            for sign in (1, -1):
                vote = doppler.forward_speed(x.points * [1, 1, sign], w, self.cfg, (v, 0.15 * v))
                if vote and vote[1].sum() >= self.cfg.vote_min:
                    ratios.append(sign * v / vote[0])
                    a, d = x.points[vote[1], 1], sign * x.points[vote[1], 2]
                    sides.append([w, *np.linalg.lstsq(np.column_stack([np.cos(a), np.sin(a)]), -d, rcond=None)[0]])
                    break
        if len(ratios) < LEAST:
            self.notes.append("  Speed: not compared, too few scans with a clear speed above 3 m/s and RTK")
            return
        ratio, fits = float(np.median(ratios)), np.array(sides)
        fastest = Profile.of(self.s.radar).fastest
        self.notes.append(f"  Speed: RTK's is {abs(ratio):.4f} times the radar's")
        if ratio < 0:
            self.advice["radar.iq_swapped"] = not self.s.radar.iq_swapped
            self.problems.append("The radar's speeds have the wrong sign")
            return
        if abs(ratio - 1) > 0.004:
            self.advice["radar.speed_scale"] = round(self.s.radar.speed_scale * ratio, 4)
        if len(self.path) and self.path[:, 4].max() > 0.95 * fastest:
            self.problems.append(f"The drive was faster than the radar can measure ({fastest:.1f} m/s)")
        straight, bend = np.abs(fits[:, 0]) < STRAIGHT, np.abs(fits[:, 0]) > BEND
        if straight.sum() >= LEAST:
            off = math.degrees(float(np.median(np.arctan2(fits[straight, 2], fits[straight, 1]))))
            self.notes.append(f"  Direction: straight ahead is measured at {off:+.2f}°")
            if abs(off) > 0.5:
                self.advice["radar.turned_left_deg"] = round(self.s.radar.turned_left_deg - off, 2)
        if (
            bend.sum() >= LEAST and self.cfg.radar_ahead_m > 0.5
        ):  # in a bend the radar, ahead of the axle, also moves sideways
            side = float(np.median(fits[bend, 2] / (fits[bend, 0] * self.cfg.radar_ahead_m)))
            self.notes.append(f"  Left and right: {side:+.2f}, where +1 is right and -1 is mirrored")
            if side < -0.3:
                self.advice["radar.mirrored"] = not self.s.radar.mirrored
                self.problems.append("The radar swaps left and right")

    def _pairs(self, name: str, what: str, pair: Any) -> None:
        if pair.slips:
            self.problems.append(f"The {name} missed a pulse or gave an extra one, {pair.slips} times")
        if pair.dropped:
            self.notes.append(f"  {pair.dropped} {what} did not fit a pulse and were left out")

    def camera(self) -> None:
        views = self.got.get("camera", [])
        if not views:
            self.problems.append("The camera gave no pictures")
            return
        features = np.median([len(v.ids) for v in views])
        self.notes.append(f"Camera: {len(views)} pictures, {features:.0f} features in a typical one")
        self._pairs("camera", "pictures", self.joiner.pairs["camera"])
        if features < 15:
            self.problems.append("The camera sees few features. Look at the exposure and the focus")
        # Each feature must fit one fixed point. A camera that points elsewhere than assumed spoils that for all of them
        clock, rate, shift = self.joiner.clock, self.joiner.rate, 0.25
        t = np.array([(round(n - shift) / rate) if (n := clock.number(v.t)) is not None else math.nan for v in views])
        x, y, h, speed = (self.at(t, k) for k in (1, 2, 3, 4))
        ahead = self.cfg.camera_ahead_m
        tracks: dict[int, list[tuple[float, float, float]]] = {}
        for i, v in enumerate(views):
            if speed[i] > 2:
                eye = float(x[i] + ahead * math.cos(h[i])), float(y[i] + ahead * math.sin(h[i]))
                for number, b in zip(v.ids, v.bearings.tolist(), strict=True):
                    if abs(b) > 0.05:  # straight ahead, directions hardly change
                        tracks.setdefault(number, []).append((*eye, float(h[i]) + b))
        long = [np.array(q) for q in tracks.values() if len(q) >= 6][:400]
        if len(long) < LEAST:
            self.notes.append("  Direction: not compared, too few features were seen for long")
            return
        offs = np.radians(np.arange(-12, 12.01, 0.1))
        miss = np.zeros((len(long), len(offs)))
        for i, q in enumerate(long):
            a = q[:, 2] + offs[:, None]
            m = np.stack([np.sin(a), -np.cos(a)], axis=-1)
            right = (m * q[:, :2]).sum(axis=-1)
            point = np.linalg.solve(
                np.einsum("oki,okj->oij", m, m) + 1e-9 * np.eye(2), np.einsum("oki,ok->oi", m, right)[..., None]
            )
            left = np.einsum("oki,oi->ok", m, point[..., 0]) - right
            far = np.hypot(*(point[..., 0] - q[:, :2].mean(axis=0)).T)
            miss[i] = np.sqrt((left**2).mean(axis=1)) / np.maximum(1, far)
        off = -math.degrees(float(offs[np.median(miss, axis=0).argmin()]))
        self.notes.append(f"  Direction: straight ahead is measured at {off:+.1f}°")
        if "rtk.heading_offset_deg" in self.advice:
            self.notes.append("  (this includes the error of the RTK heading: correct that first)")
        elif abs(off) > 0.4:
            self.advice["camera.turned_left_deg"] = round(self.s.camera.turned_left_deg - off, 2)


def check(folder: Path, s: Settings, cfg: Config) -> Checker:
    got = decode_all(folder, s)
    _, joiner = join_all(got, s, (folder / MARK).exists())
    c = Checker(got, joiner, s, cfg)
    c.run()
    if not joiner.frames:
        c.problems.append("No frame could be made from this recording")
    elif joiner.holes:
        c.problems.append(f"{joiner.holes} frames have no turn rate and count as lost")
    return c
