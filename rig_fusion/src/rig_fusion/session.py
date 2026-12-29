"""One drive from its first line to its results. Used by the command line and by the web server."""

from __future__ import annotations

import csv
import io
import logging
import threading
import time
from collections.abc import Iterable
from importlib import resources
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from .config import Config
from .frames import DriveBroken, Header, LogError, parse_frame, parse_header
from .fusion import Fusion, Step
from .geometry import Array, wrap
from .solver import SolveError
from .stream import read_lines

log = logging.getLogger(__name__)
BATCH = 300  # scans sent to a browser at once
MAX_BAD_LINES = 1000


def read_truth(text: str) -> Array:
    """A surveyed path for comparison: rows of time (s), x (cm), y (cm) and heading (degrees)."""
    try:
        rows = [
            [float(r[k]) for k in ("t_s", "x_cm", "y_cm", "heading_deg")] for r in csv.DictReader(io.StringIO(text))
        ]
        out = np.array(rows).reshape(-1, 4)
    except (KeyError, TypeError, ValueError, csv.Error) as e:
        raise LogError("The surveyed path must have the columns t_s, x_cm, y_cm and heading_deg") from e
    if not np.isfinite(out).all() or (np.diff(out[:, 0]) <= 0).any():
        raise LogError("The surveyed path must hold numbers, in order of time")
    return out * [1, 0.01, 0.01, np.pi / 180]


def find_drive(name: str, folder: Path | None = None) -> tuple[Path, Path]:
    """The files of a drive: its log, and its surveyed path, which may not exist."""
    if name == "demo":
        data = Path(str(resources.files("rig_fusion") / "data"))
        return data / "truck.jsonl.gz", data / "truck.truth.csv"
    path = folder / name if folder else Path(name)
    return path, path.with_name(path.name.removesuffix(".gz").removesuffix(".jsonl") + ".truth.csv")


class Session:
    """Safe to use from several threads: one feeds lines, others ask for snapshots."""

    def __init__(self, name: str, cfg: Config, truth: Array | None = None) -> None:
        self.name, self.cfg, self.truth = name, cfg, truth
        self.state, self.message = "waiting", ""
        self.bad_lines = 0
        self.fusion: Fusion | None = None
        self.live: list[Array] = []
        # One entry per scan: numbers for the browser, and radar points (cm, seen from the vehicle)
        self._shown: list[tuple[list[Any], NDArray[np.int16]]] = []
        self._changed: list[int] = []  # for each solve, the first scan it moved
        self._lock = threading.Lock()

    def feed(self, line: str) -> Step | None:
        """Use one line. A line that cannot be read is skipped; DriveBroken ends the drive."""
        with self._lock:
            if self.fusion is None:
                self.fusion = Fusion(parse_header(line), self.cfg)
                self.state = "running"
                return None
            try:
                frame = parse_frame(line)
            except LogError as e:
                self.bad_lines += 1
                if self.bad_lines == 1:
                    log.warning("Skipped a line after frame %d: %s", len(self.fusion) - 1, e)
                if self.bad_lines > MAX_BAD_LINES:
                    raise DriveBroken(f"More than {MAX_BAD_LINES} lines could not be read") from e
                return None
            step = self.fusion.add(frame)
            if step is None:
                return None
            self.live.extend([np.full(3, np.nan)] * (len(self.fusion) - len(self.live) - 1))  # lost scans
            self.live.append(step.pose)
            if step.corrected:
                self._changed.append(max(0, len(self.fusion) - self.cfg.window_scans))
            r, a = frame.radar[step.fixed, 0], frame.radar[step.fixed, 1]
            spots = np.column_stack([self.cfg.radar_ahead_m + r * np.cos(a), r * np.sin(a)]) * 100
            pose = step.pose.round(4).tolist()
            row = [len(self.fusion) - 1, round(step.t, 3), *pose, round(step.speed, 3), step.sure, step.rtk]
            self._shown.append(([*row, step.features], spots.clip(-32000, 32000).round().astype(np.int16)))
            return step

    def follow(self, lines: Iterable[str], stop: threading.Event, speed: float = 0) -> None:
        """Feed every line, then finish. speed 1 plays at the pace of the real drive; 0 as fast as possible."""
        message, began, first = "", time.monotonic(), None
        try:
            for line in lines:
                if stop.is_set():
                    message = "Stopped early"
                    break
                step = self.feed(line)
                if step and speed > 0:
                    first = step.t if first is None else first
                    stop.wait(max(0.0, (step.t - first) / speed - (time.monotonic() - began)))
        except (LogError, OSError) as e:
            message = str(e)
            log.warning("The drive ended early: %s", message)
        self.finish(message)

    def finish(self, message: str = "") -> None:
        with self._lock:
            if self.fusion is None or not len(self.fusion):
                self.state = "failed"
                self.message = message or (
                    "RTK never gave a starting position" if self.fusion is not None else "No readings arrived"
                )
                return
            try:
                self.fusion.finish()
                self._changed.append(0)
                self.state, self.message = "finished", message
            except SolveError as e:
                self.state, self.message = "failed", f"{message}. {e}".lstrip(". ")

    def _error(self, path: Array) -> dict[str, float] | None:
        """How far the path is from the surveyed one, in centimetres."""
        assert self.fusion is not None
        if self.truth is None or not len(self.truth) or not len(path):
            return None
        t, known = self.fusion.times[: len(path)], self.truth
        inside = (t >= known[0, 0] - 1e-6) & (t <= known[-1, 0] + 1e-6) & np.isfinite(path[:, 0])
        if not inside.any():
            return None
        off = np.hypot(*(path[inside, k] - np.interp(t[inside], known[:, 0], known[:, 1 + k]) for k in (0, 1)))
        return {"average_cm": round(float(off.mean()) * 100, 2), "largest_cm": round(float(off.max()) * 100, 2)}

    def _summary(self) -> dict[str, Any]:
        f = self.fusion
        out: dict[str, Any] = {
            "name": self.name,
            "state": self.state,
            "message": self.message,
            "bad_lines": self.bad_lines,
        }
        if f is None:
            return out
        path = f.path
        steps = np.hypot(*np.diff(path[:, :2], axis=0).T) if len(path) > 1 else np.zeros(1)
        done = self.state == "finished"
        return out | {
            "simulated": f.header.simulated,
            "scans": len(f),
            "seconds": round(max(0, len(f) - 1) * f.dt, 3),
            "distance_cm": round(float(steps.sum()) * 100, 1),
            "lost_scans": f.lost_total,
            "waiting_scans": f.waiting,
            "late_scans": f.late,
            "failed_solves": f.failed,
            "rtk_agree_percent": round(f.share * 100, 1),
            "gyro_error_deg_per_s": round(float(np.degrees(f.hidden[0])), 4),
            "camera_delay_ms": round(float(f.hidden[1]) * 1000, 2),
            "rtk_delay_ms": round(float(f.hidden[2]) * 1000, 2),
            "error_live": self._error(np.array(self.live).reshape(-1, 3)),
            "error_finished": self._error(path) if done else None,
        }

    def summary(self) -> dict[str, Any]:
        with self._lock:
            return self._summary()

    def path_csv(self) -> str:
        with self._lock:
            f = self.fusion
            out = ["t_s,x_cm,y_cm,heading_deg"]
            if f is not None:
                rows = np.column_stack([f.times, f.path[:, :2] * 100, np.degrees(wrap(f.path[:, 2]))])
                out += [f"{t:.3f},{x:.2f},{y:.2f},{h:.3f}" for t, x, y, h in rows]
            return "\n".join(out) + "\n"

    def snapshot(self, after: int, revision: int) -> dict[str, Any]:
        """What is new since the browser last asked: scans from row after, and the path if it was solved again."""
        with self._lock:
            after, revision = max(0, after), max(0, revision)
            scans = [[*row, spots.ravel().tolist()] for row, spots in self._shown[after : after + BATCH]]
            out = {"summary": self._summary(), "scans": scans, "more": after + BATCH < len(self._shown)}
            out["revision"] = len(self._changed)
            if self.fusion is not None and revision < len(self._changed):
                start = min(self._changed[revision:])
                out["path"] = {"from": start, "poses": self.fusion.path[start:].round(4).tolist()}
            if after == 0 and self.truth is not None:
                out["truth"] = self.truth[:, 1:3].round(3).tolist()
            return out


def check_log(lines: Iterable[str]) -> dict[str, Any]:
    """Counts what is in a log and looks for problems, without solving anything."""
    header: Header | None = None
    frames = bad = lost = no_rtk = longest = back = late = 0
    points: list[int] = []
    features: list[int] = []
    first = last = None
    example = ""
    for line in lines:
        if header is None:
            header = parse_header(line)
            continue
        try:
            f = parse_frame(line)
        except LogError as e:
            bad, example = bad + 1, example or f"after {frames} frames: {e}"
            continue
        frames += 1
        first = first or f
        if last is not None:
            lost += max(0, f.seq - last.seq - 1)
            back += f.seq <= last.seq
        late += abs(f.t - first.t - (f.seq - first.seq) * header.dt) > header.dt / 2
        no_rtk = 0 if f.rtk is not None else no_rtk + 1
        longest, last = max(longest, no_rtk), f
        points.append(len(f.radar))
        features.append(len(f.ids))
    if header is None:
        raise LogError("The file is empty")
    problems = []
    if bad:
        problems.append(f"{bad} lines could not be read, the first {example}")
    if lost:
        problems.append(f"{lost} frames are missing: count the timing pulses against the recording")
    if back:
        problems.append(f"{back} frames are out of order")
    if late:
        problems.append(f"{late} frames have a time that does not match their number")
    if not frames:
        problems.append("There are no frames")
    elif longest == frames:
        problems.append("There is no RTK at all, so the path will drift")
    if points and np.median(points) < 20:
        problems.append("There are few radar points: the speed will often be uncertain")
    return {
        "frames": frames,
        "seconds": round(last.t - first.t, 3) if first and last else 0,
        "scans_per_second": round(1 / header.dt, 3),
        "missing_frames": lost,
        "unreadable_lines": bad,
        "longest_without_rtk_s": round(longest * header.dt, 3),
        "radar_points_per_scan": float(np.median(points)) if points else 0,
        "camera_features_per_scan": float(np.median(features)) if features else 0,
        "start_known": header.start is not None,
        "simulated": header.simulated,
        "problems": problems,
    }


def open_session(name: str, cfg: Config, folder: Path | None = None) -> tuple[Session, Path]:
    path, truth = find_drive(name, folder)
    known = read_truth(truth.read_text(encoding="utf-8")) if truth.is_file() else None
    return Session(name, cfg, known), path


__all__ = ["Session", "check_log", "find_drive", "open_session", "read_lines", "read_truth"]
