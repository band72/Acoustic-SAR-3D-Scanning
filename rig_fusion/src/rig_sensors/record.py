"""Runs the sensors, each in a process of its own, and joins their readings while they come in.

A sensor that fails is tried again; the others go on meanwhile. Raw data is written before anything else is done
with it, so a mistake in the settings never costs a drive.
"""

from __future__ import annotations

import concurrent.futures
import contextlib
import json
import logging
import multiprocessing
import multiprocessing.connection
import queue
import shutil
import signal
import threading
import time
from collections.abc import Callable, Iterator
from multiprocessing.connection import Connection
from pathlib import Path
from typing import Any

from rig_fusion.frames import LogError
from rig_fusion.stream import write_file

from .clock import ClockDecoder, ClockRestarted, Tick
from .devices import SensorError, open_device
from .imu import ImuDecoder, Turn
from .join import Joiner
from .raw import FILES, KEEP_FREE, Chunk, RawWriter, read_raw
from .rtk import Fix, RtkDecoder
from .settings import Settings

log = logging.getLogger(__name__)
COPY = "sensors.toml"  # the settings, kept with the recording
MARK = "simulated"  # a file of this name marks a recording that came from rig-sensors simulate


def decoder(sensor: str, s: Settings) -> Any:
    if sensor == "clock":
        return ClockDecoder()
    if sensor == "rtk":
        return RtkDecoder(s.rtk)
    if sensor == "imu":
        return ImuDecoder(s.imu)
    if sensor == "radar":
        from .radar import RadarDecoder

        return RadarDecoder(s.radar)
    from .camera import CameraDecoder

    return CameraDecoder(s.camera)


def begin(folder: Path) -> float:
    """The time at which a recording starts."""
    firsts = [next(read_raw(folder, n), None) for n in FILES if (folder / FILES[n]).exists()]
    times = [c.t for c in firsts if c]
    if not times:
        raise LogError(f"There is no raw recording in {folder}")
    return min(times)


def replay(folder: Path, sensor: str, shift: float, stop: Any) -> Iterator[Chunk]:
    """A recording in place of a sensor, at the pace at which it was made."""
    for c in read_raw(folder, sensor):
        t = c.t + shift
        while (wait := t - time.monotonic()) > 0:
            if stop.wait(min(wait, 0.2)):
                return
        if stop.is_set():
            return
        yield Chunk(t, c.data, c.count, c.lost)


def _until_closed(line: Connection, stop: threading.Event) -> None:
    """The main process closes this pipe to stop a sensor's process. If the main one dies, that closes it as well."""
    with contextlib.suppress(EOFError, OSError):
        line.recv()
    stop.set()


def _send(readings: queue.Queue[Any], line: Connection) -> None:
    """Hand over readings, so that a main process that is busy for a moment does not hold up the sensor."""
    with contextlib.suppress(OSError):  # nobody listens any more
        while True:
            reading = readings.get()
            line.send(reading)
            if reading is None:
                return
    while readings.get() is not None:
        pass


def _work(
    sensor: str, s: Settings, folder: Path | None, source: Path | None, shift: float, line: Connection, life: Connection
) -> None:
    """One sensor's process. It has pipes of its own and shares no locks, so its end cannot block another process."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C reaches every process; the main one decides
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    stop, out = threading.Event(), queue.Queue[Any](20000)
    threading.Thread(target=_until_closed, args=(life, stop), daemon=True).start()
    sender = threading.Thread(target=_send, args=(out, line))
    sender.start()
    raw = None
    try:
        decode = decoder(sensor, s)
        raw = RawWriter(folder, sensor) if folder else None
        while not stop.is_set():
            try:
                for c in replay(source, sensor, shift, stop) if source else open_device(sensor, s, stop):
                    if raw:
                        try:
                            raw.add(c)
                        except OSError as e:  # the disk is full: go on without raw data
                            log.error("%s: raw data is no longer recorded: %s", sensor, e)
                            raw.close()
                            raw = None
                    for reading in decode.feed(c):
                        out.put(reading)
                if source:
                    return
            except (SensorError, OSError) as e:
                out.put(str(e))
                stop.wait(2)
    except (LogError, OSError) as e:
        out.put(str(e))
    finally:
        if raw:
            raw.close()
        out.put(None)
        sender.join()


class Status:
    """What each sensor is doing, in words, for the screen and for the web page."""

    def __init__(self, s: Settings) -> None:
        self.s = s
        self.sensors = s.sensors
        self.errors = dict.fromkeys(s.sensors, "")
        self._times: dict[str, list[float]] = {n: [] for n in s.sensors}
        self._latest: dict[str, Any] = {}

    def add(self, sensor: str, reading: Any) -> None:
        if isinstance(reading, Tick) and reading.second:
            return
        self.errors[sensor] = ""
        self._times[sensor].append(time.monotonic())
        self._latest[sensor] = reading

    def report(self, joiner: Joiner, folder: Path | None, running: bool = True, message: str = "") -> dict[str, Any]:
        now, out = time.monotonic(), []
        for n in self.sensors:
            self._times[n] = recent = [t for t in self._times[n] if now - t < 3]
            rate = max(0, len(recent) - 1) / max(0.5, recent[-1] - recent[0]) if recent else 0.0
            good, text = self._describe(n, rate, joiner)
            out.append({"name": n, "good": good and not self.errors[n], "text": self.errors[n] or text})
        minutes = round(minutes_left(self.s, folder)) if folder else None
        state = {"running": running, "message": message, "frames": joiner.frames, "missing": joiner.holes}
        return state | {"minutes_left": minutes, "sensors": out}

    def _describe(self, n: str, rate: float, joiner: Joiner) -> tuple[bool, str]:
        got, wanted = self._latest.get(n), self.s.clock.rate_hz
        if not rate:
            return False, "No pulses. Has the RTK receiver found satellites?" if n == "clock" else "No data"
        if n == "clock":
            return rate > 0.9 * wanted, f"{rate:.1f} pulses a second"
        if isinstance(got, Fix):
            return got.pose is not None, f"{got.kind.capitalize()}, {rate:.0f} a second"
        if isinstance(got, Turn):
            return rate > 0.8 * self.s.imu.rate_hz, f"{rate:.0f} a second, turning {got.rate * 57.29578:+.1f}°/s"
        pair = joiner.pairs[n]
        extra = f", {pair.dropped} not paired" if pair.dropped else ""
        good = rate > 0.9 * wanted
        if n == "radar":
            assert got is not None
            points = len(got.points)
            return good and points > 0, f"{rate:.1f} scans a second, {points} points, {got.lost:.1%} lost{extra}"
        features = len(got.ids) if got else 0
        return good and features > 0, f"{rate:.1f} pictures a second, {features} features{extra}"


def minutes_left(s: Settings, folder: Path) -> float:
    """How long raw data can still be recorded before the disk is full."""
    from .radar import Profile

    scan = Profile.of(s.radar).frame_bytes if s.radar.enabled else 0
    picture = s.camera.size[0] * s.camera.size[1] / 2 if s.camera.enabled else 0  # as a sharp JPEG, at most about this
    free = shutil.disk_usage(folder).free - KEEP_FREE
    return max(0.0, free / (s.clock.rate_hz * (scan + picture) + 10_000) / 60)


def record(
    s: Settings,
    folder: Path | None,
    source: Path | None,
    write: Callable[[str], None],
    stop: threading.Event,
    status_file: Path | None = None,
) -> str:
    """Run every sensor until stop is set. Returns what went wrong, or nothing."""
    if folder:
        folder.mkdir(parents=True, exist_ok=False)
        write_file(folder / COPY, s.to_toml())
        if minutes_left(s, folder) < 2:
            return "The disk is almost full, so nothing was recorded"
    simulated = source is not None and (source / MARK).exists()
    if folder and simulated:
        (folder / MARK).touch()
    shift = time.monotonic() + 3 - begin(source) if source else 0.0
    context = multiprocessing.get_context("spawn")
    joiner, status, message = Joiner(s, simulated), Status(s), ""
    workers: list[Any] = []
    lives: list[Connection] = []
    active: dict[Any, str] = {}  # the pipes that readings come from
    due = 0.0
    try:
        for n in s.sensors:
            ours, theirs = context.Pipe(duplex=False)
            life, end = context.Pipe(duplex=False)
            w = context.Process(target=_work, args=(n, s, folder, source, shift, theirs, life), name=n)
            w.start()
            theirs.close()
            life.close()
            workers.append(w)
            lives.append(end)
            active[ours] = n
        while active:
            if stop.is_set():
                _close(lives)
            for pipe in _ready(active, 0.05):
                sensor = active[pipe]
                try:
                    reading = pipe.recv()
                except (EOFError, OSError):  # a crash leaves no last word
                    message = f"The {sensor} program crashed"
                    log.error(message)
                    _close(lives)
                    del active[pipe]
                    continue
                if reading is None:
                    del active[pipe]
                elif isinstance(reading, str):
                    if reading != status.errors[sensor]:
                        log.error("%s: %s", sensor, reading)
                    status.errors[sensor] = reading
                else:
                    joiner.add(sensor, reading)
                    status.add(sensor, reading)
            for line in joiner.lines(None if source and not lives else time.monotonic()):
                write(line)
            if status_file and time.monotonic() > due:
                due = time.monotonic() + 1
                write_file(status_file, json.dumps(status.report(joiner, folder)))
        for line in joiner.lines(last=True):
            write(line)
    except ClockRestarted as e:
        message = str(e)
    except BrokenPipeError:
        message = "The program reading the frames stopped"
    finally:
        _close(lives)
        _drain(active, workers)
    if not joiner.frames and not message:
        message = _why_nothing(joiner)
    if status_file:
        write_file(status_file, json.dumps(status.report(joiner, folder, False, message)))
    return message


def _ready(active: dict[Any, str], seconds: float) -> list[Any]:
    return list(multiprocessing.connection.wait(list(active), seconds))


def _close(lives: list[Connection]) -> None:
    """Tell every sensor's process to stop."""
    while lives:
        lives.pop().close()


def _drain(active: dict[Any, str], workers: list[Any]) -> None:
    """Let every process finish: one that still has readings to hand over would wait for ever."""
    end = time.monotonic() + 10
    while active and time.monotonic() < end:
        for pipe in _ready(active, 0.2):
            try:
                if pipe.recv() is None:
                    del active[pipe]
            except (EOFError, OSError):
                del active[pipe]
    for w in workers:
        w.join(max(0.0, end - time.monotonic()))
    for w in workers:
        if w.is_alive():
            log.error("The %s program did not stop by itself", w.name)
            w.kill()
        w.join()


def _why_nothing(j: Joiner) -> str:
    if not j.clock.triggers:
        return "No frames: the timing board sent no pulses"
    if not j.started:
        return "No frames: there was never a fixed RTK position with a heading"
    return "No frames: the IMU gave no turn rate"


def decode(folder: Path, sensor: str, s: Settings) -> list[Any]:
    """Everything one sensor says in a recording."""
    d = decoder(sensor, s)
    return [reading for c in read_raw(folder, sensor) for reading in d.feed(c)]


def decode_all(folder: Path, s: Settings) -> dict[str, list[Any]]:
    there = [n for n in s.sensors if (folder / FILES[n]).exists()]
    if "clock" not in there:
        raise LogError(f"There is no recording of the timing board in {folder}")
    with concurrent.futures.ProcessPoolExecutor(len(there), multiprocessing.get_context("spawn")) as pool:
        jobs = {n: pool.submit(decode, folder, n, s) for n in there}
        return {n: job.result() for n, job in jobs.items()}


def recorded_settings(folder: Path, chosen: Path | None) -> Settings:
    if not folder.is_dir():
        raise LogError(f"There is no folder {folder}")
    copy = folder / COPY
    return Settings.load(chosen or (copy if copy.exists() else None))


def join_all(got: dict[str, list[Any]], s: Settings, simulated: bool) -> tuple[list[str], Joiner]:
    joiner = Joiner(s, simulated)
    for sensor in ("clock", "rtk", "imu", "radar", "camera"):
        for reading in got.get(sensor, []):
            joiner.add(sensor, reading)
    return joiner.lines(last=True), joiner
