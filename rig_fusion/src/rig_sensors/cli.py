"""The command line of the sensor programs. Frames go to standard output, messages to standard error."""

from __future__ import annotations

import argparse
import logging
import os
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

from rig_fusion import __version__
from rig_fusion.config import Config, ConfigError
from rig_fusion.frames import LogError
from rig_fusion.stream import write_file

from .settings import Settings

log = logging.getLogger("rig_sensors")
OK, PROBLEM, WRONG_USE = 0, 1, 2
SENSORS = ("clock", "rtk", "imu", "radar", "camera")


def _stop_on_signals() -> threading.Event:
    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())
    return stop


def _record(a: argparse.Namespace) -> int:
    from .record import record, recorded_settings

    s = recorded_settings(a.replay, a.config) if a.replay else Settings.load(a.config)
    folder = None if a.no_raw else a.output or Path(time.strftime("recording-%Y%m%d-%H%M%S"))
    stop = _stop_on_signals()

    def write(line: str) -> None:
        sys.stdout.write(line + "\n")
        sys.stdout.flush()

    if folder:
        log.info("Raw data goes to %s", folder)
    message = record(s, folder, a.replay, write, stop, a.status)
    if message:
        log.error("%s", message)
        if "stopped" in message:  # nobody reads our output any more
            os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
    return PROBLEM if message else OK


def _convert(a: argparse.Namespace) -> int:
    from .record import MARK, decode_all, join_all, recorded_settings

    s = recorded_settings(a.folder, a.config)
    lines, joiner = join_all(decode_all(a.folder, s), s, (a.folder / MARK).exists())
    if not joiner.frames:
        raise LogError("No frame could be made. Look for the reason with: rig-sensors check")
    if a.output:
        write_file(a.output, "\n".join(lines) + "\n")
        truth = a.folder / "truth.csv"
        if truth.exists():
            name = a.output.name.removesuffix(".jsonl") + ".truth.csv"
            write_file(a.output.with_name(name), truth.read_text(encoding="utf-8"))
    else:
        print("\n".join(lines))
    log.info("%d frames, %d lost, %d with an RTK position", joiner.frames, joiner.holes, joiner.with_rtk)
    return OK


def _check(a: argparse.Namespace) -> int:
    from .check import check
    from .record import recorded_settings

    got = check(a.folder, recorded_settings(a.folder, a.config), Config.load(a.fusion_config))
    print("\n".join(got.notes))
    for problem in got.problems:
        print(f"PROBLEM: {problem}")
    if got.advice:
        print("Try these settings, then check again:")
        for name, value in got.advice.items():
            table, key = name.split(".")
            print(f"  [{table}] {key} = {str(value).lower() if isinstance(value, bool) else value}")
    if not got.problems and not got.advice:
        print("No problems found")
    return PROBLEM if got.problems or got.advice else OK


def _watch(a: argparse.Namespace) -> int:
    """One sensor by itself, on the bench."""
    from .devices import SensorError, open_device
    from .record import decoder

    s, stop = Settings.load(a.config), _stop_on_signals()
    decode, due = decoder(a.sensor, s), 0.0
    try:
        for c in open_device(a.sensor, s, stop):
            for reading in decode.feed(c):
                if time.monotonic() >= due:
                    due = time.monotonic() + (0 if a.sensor == "clock" else 0.5)
                    print(_words(reading), flush=True)
    except SensorError as e:
        log.error("%s", e)
        return PROBLEM
    return OK


def _words(r: Any) -> str:
    kind = type(r).__name__
    if kind == "Tick":
        return f"{'GPS second' if r.second else 'trigger':10}  board time {r.board:.6f} s"
    if kind == "Fix":
        where = "" if not r.pose else f"  east {r.pose[0] * 100:.1f} cm  north {r.pose[1] * 100:.1f} cm"
        return f"{r.kind}{where}" + (f"  heading {r.pose[2] * 57.29578:.2f}°" if r.pose else "")
    if kind == "Turn":
        return f"turning {r.rate * 57.29578:+.2f}°/s  acceleration {', '.join(f'{x:+.3f}' for x in r.accel)} g"
    if kind == "Scan":
        near = sorted(r.points.tolist())[:4]
        some = "; ".join(f"{d * 100:.0f} cm at {b * 57.29578:+.0f}°, {v:+.2f} m/s" for d, b, v in near)
        return f"scan {r.count}: {len(r.points)} points, {r.lost:.1%} lost. Nearest: {some or 'none'}"
    return f"picture {r.count}: {len(r.ids)} features"


def _lens(a: argparse.Namespace) -> int:
    from .camera import calibrate_lens

    across, down = a.corners
    got, miss, used = calibrate_lens(a.pictures, (across, down))
    log.info("%d of %d pictures used, typical miss %.2f pixels", used, len(a.pictures), miss)
    print(f"[camera]\nsize = {got.size}\nfocal = {got.focal}\ncenter = {got.center}\ndistortion = {got.distortion}")
    if miss > 0.7:
        log.warning("The fit is poor. Use a flat board, sharp pictures, and fill the corners of the picture too")
        return PROBLEM
    return OK


def _simulate(a: argparse.Namespace) -> int:
    from .simulate import simulate

    simulate(a.folder, Settings.load(a.config), a.seconds, a.seed)
    log.info("Simulated recording in %s", a.folder)
    return OK


def _settings(a: argparse.Namespace) -> int:
    print(Settings.load(a.config).to_toml(), end="")
    return OK


def _seconds(text: str) -> float:
    value = float(text)
    if not 3 <= value <= 600:
        raise argparse.ArgumentTypeError("must be from 3 to 600")
    return value


def _parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(
        prog="rig-sensors", description="Reads the radar, camera, IMU and RTK receiver and makes a log for rig-fusion."
    )
    top.add_argument("--version", action="version", version=f"rig-sensors {__version__}")
    sub = top.add_subparsers(required=True, metavar="COMMAND")
    config = argparse.ArgumentParser(add_help=False)
    config.add_argument("-c", "--config", type=Path, metavar="FILE", help="settings file (see: rig-sensors settings)")

    p = sub.add_parser("record", parents=[config], help="read all sensors, keep the raw data and print frames")
    p.add_argument("-o", "--output", type=Path, metavar="FOLDER", help="new folder for the raw data")
    p.add_argument("--no-raw", action="store_true", help="do not keep the raw data")
    p.add_argument("--replay", type=Path, metavar="FOLDER", help="play a raw recording instead of reading the sensors")
    p.add_argument("--status", type=Path, metavar="FILE", help="write the state of every sensor here, once a second")
    p.set_defaults(go=_record)

    p = sub.add_parser("convert", parents=[config], help="make a log from a raw recording")
    p.add_argument("folder", type=Path)
    p.add_argument("-o", "--output", type=Path, metavar="FILE", help="log file to write (default: standard output)")
    p.set_defaults(go=_convert)

    p = sub.add_parser("check", parents=[config], help="look for problems in a raw recording and wrong mountings")
    p.add_argument("folder", type=Path)
    p.add_argument(
        "--fusion-config", type=Path, metavar="FILE", help="rig-fusion's settings, for the mounting positions"
    )
    p.set_defaults(go=_check)

    p = sub.add_parser("watch", parents=[config], help="show what one sensor says, on the bench")
    p.add_argument("sensor", choices=SENSORS)
    p.set_defaults(go=_watch)

    p = sub.add_parser("lens", help="find the lens numbers from pictures of a checkerboard")
    p.add_argument("pictures", type=Path, nargs="+")
    p.add_argument("--corners", type=int, nargs=2, default=(9, 6), metavar=("ACROSS", "DOWN"), help="inner corners")
    p.set_defaults(go=_lens)

    p = sub.add_parser("simulate", parents=[config], help="write a simulated raw recording, to try the programs")
    p.add_argument("folder", type=Path)
    p.add_argument("--seconds", type=_seconds, default=20)
    p.add_argument("--seed", type=int, default=1)
    p.set_defaults(go=_simulate)

    p = sub.add_parser("settings", parents=[config], help="print all settings, as a file to edit")
    p.set_defaults(go=_settings)
    return top


def main(argv: list[str] | None = None) -> int:
    a = _parser().parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s", stream=sys.stderr)
    try:
        return int(a.go(a))
    except ImportError as e:
        log.error("%s. Install the sensor packages with: pip install '.[sensors]'", e)
    except (ConfigError, LogError, OSError) as e:
        log.error("%s", e)
    return WRONG_USE
