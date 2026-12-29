"""The command line. Results go to standard output or to files, messages to standard error."""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import sys
import threading
from pathlib import Path
from typing import Any

from . import __version__
from .config import Config, ConfigError
from .frames import DriveBroken, LogError
from .fusion import Step
from .session import Session, check_log, find_drive, open_session, read_truth
from .stream import Recorder, follow, open_pipe, read_lines, write_file

log = logging.getLogger("rig_fusion")
OK, PROBLEM, WRONG_USE = 0, 1, 2


def _stop_on_signals() -> threading.Event:
    """Ctrl+C or systemctl stop: finish the drive and save it. A second signal ends the program at once."""
    stop = threading.Event()

    def handle(number: int, _frame: Any) -> None:
        signal.signal(number, signal.SIG_DFL)
        stop.set()

    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, handle)
    return stop


def _save(session: Session, folder: Path) -> None:
    write_file(folder / "path.csv", session.path_csv())
    write_file(folder / "summary.json", json.dumps(session.summary(), indent=2) + "\n")
    log.info("Saved path.csv and summary.json in %s", folder)


def _report(s: dict[str, Any]) -> str:
    out = [f"{s['name']}: {s['state']}" + (f" ({s['message']})" if s["message"] else "")]
    if "scans" in s:
        note = " (simulated)" if s["simulated"] else ""
        out.append(f"  {s['scans']} scans, {s['seconds']:g} s, {s['distance_cm']:,.0f} cm driven{note}")
        gyro, camera, rtk = s["gyro_error_deg_per_s"], s["camera_delay_ms"], s["rtk_delay_ms"]
        out.append(f"  Gyroscope error {gyro:.3f} °/s, camera {camera:.1f} ms late, RTK {rtk:.1f} ms late")
        if s["lost_scans"] or s["bad_lines"]:
            out.append(f"  {s['lost_scans']} lost scans bridged, {s['bad_lines']} lines skipped")
        for key, name in (("error_finished", "Finished path"), ("error_live", "Live position")):
            if s[key]:
                out.append(
                    f"  {name}: {s[key]['average_cm']:.1f} cm off on average, {s[key]['largest_cm']:.1f} cm at most"
                )
    return "\n".join(out)


def _run(a: argparse.Namespace) -> int:
    session, path = open_session(a.log, Config.load(a.config))
    if a.truth:
        session.truth = read_truth(a.truth.read_text(encoding="utf-8"))
    if not path.is_file():
        raise FileNotFoundError(2, "No such log", str(path))
    session.follow(read_lines(path), _stop_on_signals())
    if session.state == "finished" and a.output:
        _save(session, a.output)
    s = session.summary()
    print(json.dumps(s, indent=2) if a.json else _report(s))
    return OK if session.state == "finished" and not session.message else PROBLEM


def _live_line(step: Step) -> str:
    x, y, h = step.pose
    return json.dumps(
        {
            "seq": step.seq,
            "t": step.t,
            "x_cm": round(x * 100, 2),
            "y_cm": round(y * 100, 2),
            "heading_deg": round(h * 57.29577951308232, 3),
            "speed_m_per_s": round(step.speed, 3),
            "speed_sure": step.sure,
            "rtk": step.rtk,
            "corrected": step.corrected,
        }
    )


def _live(a: argparse.Namespace) -> int:
    session, stop = Session("live", Config.load(a.config)), _stop_on_signals()
    recorder = Recorder(a.record) if a.record else None
    fd = sys.stdin.fileno() if a.input == "-" else open_pipe(Path(a.input))
    message = ""
    try:
        for line in follow(fd, stop):
            if recorder:
                recorder.add(line)
            step = session.feed(line)
            if step:
                print(_live_line(step), flush=True)
    except LogError as e:
        message = str(e)
        log.error("The drive ended early: %s", message)
    except BrokenPipeError:  # whoever read our positions has gone; still save the drive
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        message = "The program reading the positions stopped"
        log.error(message)
    finally:
        if recorder:
            recorder.close()
        session.finish(message)
    if session.state == "finished" and a.output:
        _save(session, a.output)
    print(_report(session.summary()), file=sys.stderr)
    return OK if session.state == "finished" and not message else PROBLEM


def _check(a: argparse.Namespace) -> int:
    got = check_log(read_lines(find_drive(a.log)[0]))
    if a.json:
        print(json.dumps(got, indent=2))
    else:
        for key, value in got.items():
            if key != "problems":
                print(f"{key.replace('_', ' '):26} {value}")
        print("\n".join(f"PROBLEM: {p}" for p in got["problems"]) or "No problems found")
    return PROBLEM if got["problems"] else OK


def _serve(a: argparse.Namespace) -> int:
    from .server import serve

    return serve(a.host, a.port, a.data, a.input, _stop_on_signals(), a.sensors)


def _settings(a: argparse.Namespace) -> int:
    print(Config.load(a.config).to_toml(), end="")
    return OK


def _parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(
        prog="rig-fusion", description="Finds a vehicle's path from radar, camera, IMU and RTK readings."
    )
    top.add_argument("--version", action="version", version=f"rig-fusion {__version__}")
    top.add_argument("-v", "--verbose", action="store_true", help="show more messages")
    sub = top.add_subparsers(required=True, metavar="COMMAND")
    config = argparse.ArgumentParser(add_help=False)
    config.add_argument("-c", "--config", type=Path, metavar="FILE", help="settings file (see: rig-fusion settings)")

    p = sub.add_parser("serve", help="open the program in a browser, on this computer, a tablet or a phone")
    p.add_argument(
        "--host",
        default="127.0.0.1",
        help="0.0.0.0 lets other devices connect with an access code (default: this computer only)",
    )
    p.add_argument("--port", type=int, default=8770)
    p.add_argument(
        "--data",
        type=Path,
        default=Path("drives"),
        metavar="FOLDER",
        help="where drives and settings are kept (default: drives)",
    )
    p.add_argument("--input", type=Path, metavar="PIPE", help="named pipe that delivers live readings")
    p.add_argument(
        "--sensors",
        type=Path,
        metavar="FILE",
        help="settings file of rig-sensors: lets the browser record drives with this computer's sensors. "
        "Or the folder of a raw recording, which is then played in place of the sensors",
    )
    p.set_defaults(go=_serve)

    p = sub.add_parser("run", parents=[config], help="solve a recorded drive")
    p.add_argument("log", help='log file (.jsonl or .jsonl.gz), or "demo"')
    p.add_argument("-o", "--output", type=Path, metavar="FOLDER", help="save path.csv and summary.json here")
    p.add_argument("--truth", type=Path, metavar="CSV", help="surveyed path to compare with")
    p.add_argument("--json", action="store_true", help="print the summary as JSON")
    p.set_defaults(go=_run)

    p = sub.add_parser("live", parents=[config], help="read frames from a pipe and print positions as they come")
    p.add_argument("--input", default="-", metavar="PIPE", help="named pipe to read (default: standard input)")
    p.add_argument("-o", "--output", type=Path, metavar="FOLDER", help="save path.csv and summary.json here at the end")
    p.add_argument("--record", type=Path, metavar="FILE", help="keep the readings in a new log file")
    p.set_defaults(go=_live)

    p = sub.add_parser("check", help="look for problems in a log without solving it")
    p.add_argument("log", help='log file, or "demo"')
    p.add_argument("--json", action="store_true")
    p.set_defaults(go=_check)

    p = sub.add_parser("settings", parents=[config], help="print all settings, as a file to edit")
    p.set_defaults(go=_settings)
    return top


def main(argv: list[str] | None = None) -> int:
    a = _parser().parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if a.verbose else logging.INFO, format="%(levelname)s: %(message)s", stream=sys.stderr
    )
    try:
        return int(a.go(a))
    except (ConfigError, DriveBroken, LogError, OSError) as e:
        log.error("%s", e)
        return WRONG_USE
