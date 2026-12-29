"""The web interface. It uses only Python's own HTTP server.

On this computer it needs no access code. When other devices may connect (--host 0.0.0.0), each browser must
give the code printed at the start; it is then remembered in a cookie that scripts cannot read.
"""

from __future__ import annotations

import hmac
import json
import logging
import os
import re
import secrets
import socket
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Callable
from http import HTTPStatus
from http.cookies import CookieError, SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib import resources
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, unquote, urlsplit

from . import __version__
from .config import Config, ConfigError
from .frames import LogError, parse_header
from .session import Session, check_log, find_drive, open_session, read_truth
from .stream import Recorder, follow, open_pipe, read_lines, write_file

log = logging.getLogger(__name__)
MAX_UPLOAD = 1 << 30  # bytes
MAX_BODY = 1 << 16
DRIVE_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._-]{0,99}\.(jsonl|jsonl\.gz|truth\.csv)")
FILES = {
    "/": ("index.html", "text/html"),
    "/app.js": ("app.js", "text/javascript"),
    "/style.css": ("style.css", "text/css"),
}
LETTERS = "abcdefghjkmnpqrstuvwxyz23456789"  # none that look alike

POLICY = (
    "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src data:; "
    "base-uri 'none'; form-action 'none'; frame-ancestors 'none'"
)


class Refused(Exception):
    """A request that cannot be carried out, with the reason to show."""

    def __init__(self, status: HTTPStatus, reason: str) -> None:
        super().__init__(reason)
        self.status = status


class App:
    """Everything the web interface can do, apart from HTTP itself."""

    def __init__(self, data: Path, pipe: Path | None, sensors: Path | None = None) -> None:
        self.data, self.pipe, self.sensors = data, pipe, sensors
        data.mkdir(parents=True, exist_ok=True)
        self.settings_file = data / "settings.toml"
        self.cfg = Config.load(self.settings_file if self.settings_file.exists() else None)
        self.sessions: dict[str, Session] = {}
        self.count = {"live": 0, "replay": 0}  # lets a browser notice that another drive has begun
        self.stopping = threading.Event()
        self._replay_stop = threading.Event()
        self._replay: threading.Thread | None = None
        self._lock = threading.Lock()
        self._recorder: subprocess.Popen[bytes] | None = None  # rig-sensors, while it runs
        self.recording: threading.Thread | None = None
        self._status_file = data / ".sensors.json"
        self._broken = ""

    def drives(self) -> list[dict[str, Any]]:
        found = [p for p in self.data.iterdir() if p.is_file() and DRIVE_NAME.fullmatch(p.name) and ".jsonl" in p.name]
        found.sort(key=lambda p: p.stat().st_mtime, reverse=True)
        out = [
            {"name": p.name, "size": p.stat().st_size, "surveyed": find_drive(p.name, self.data)[1].is_file()}
            for p in found
        ]
        return [*out, {"name": "demo", "size": 0, "surveyed": True}]

    def status(self) -> dict[str, Any]:
        return {
            "version": __version__,
            "drives": self.drives(),
            "live": self.pipe is not None or self.sensors is not None,
            "sensors": self.sensors is not None,
            "settings": self.cfg.describe(),
        }

    def existing(self, name: Any) -> Path:
        if not isinstance(name, str) or (name != "demo" and not (DRIVE_NAME.fullmatch(name) and ".jsonl" in name)):
            raise Refused(HTTPStatus.BAD_REQUEST, "That is not the name of a drive")
        path = find_drive(name, self.data)[0]
        if not path.is_file():
            raise Refused(HTTPStatus.NOT_FOUND, "There is no such drive")
        return path

    def run(self, name: Any, speed: Any) -> None:
        self.existing(name)
        if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not 0 <= speed <= 100:
            raise Refused(HTTPStatus.BAD_REQUEST, "The speed must be between 0 and 100")
        with self._lock:
            self._end_replay()
            session, path = open_session(name, self.cfg, None if name == "demo" else self.data)
            self._replay_stop = stop = threading.Event()
            self.sessions["replay"] = session
            self.count["replay"] += 1
            self._replay = threading.Thread(target=session.follow, args=(read_lines(path), stop, speed), daemon=True)
            self._replay.start()

    def _end_replay(self) -> None:
        self._replay_stop.set()
        if self._replay:
            self._replay.join(30)

    def stop_replay(self) -> None:
        with self._lock:
            self._end_replay()

    def session(self, which: str) -> Session:
        if which not in self.sessions:
            raise Refused(HTTPStatus.NOT_FOUND, "No drive is open")
        return self.sessions[which]

    def save_settings(self, values: Any) -> None:
        if not isinstance(values, dict):
            raise Refused(HTTPStatus.BAD_REQUEST, "Settings must be an object")
        cfg = Config.from_mapping(values)
        write_file(self.settings_file, cfg.to_toml())
        self.cfg = cfg

    def record(self) -> None:
        """Start rig-sensors. Its frames become the live drive; it keeps the raw data itself."""
        if self.sensors is None:
            raise Refused(HTTPStatus.NOT_FOUND, "This program was started without --sensors")
        with self._lock:
            if self.recording and self.recording.is_alive():
                raise Refused(HTTPStatus.CONFLICT, "A recording is under way, or its path is still being solved")
            self._status_file.unlink(missing_ok=True)
            self._broken = ""
            raw = self.data / "recordings" / time.strftime("%Y%m%d-%H%M%S")
            source: list[str | Path] = ["--replay", self.sensors] if self.sensors.is_dir() else ["-c", self.sensors]
            command: list[str | Path] = [
                sys.executable,
                "-m",
                "rig_sensors",
                "record",
                *source,
                "-o",
                raw,
                "--status",
                self._status_file,
            ]
            self._recorder = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)  # noqa: S603
            self.recording = threading.Thread(target=self._follow_recorder, args=(self._recorder,))
            self.recording.start()

    def _follow_recorder(self, recorder: subprocess.Popen[bytes]) -> None:
        assert recorder.stdout is not None
        try:
            with recorder.stdout as pipe:
                self._live_drive(pipe.fileno())
                live = self.sessions.get("live")
                if recorder.poll() is None and not self.stopping.is_set() and live and live.message:
                    self._broken = "The live path ended early. The raw data is still being recorded"
                while recorder.poll() is None and not self.stopping.is_set() and os.read(pipe.fileno(), 1 << 16):
                    pass  # an unread pipe would stop the recording
        except Exception:
            log.exception("The recording failed")
        finally:
            self.stop_recorder()
            recorder.wait()

    def stop_recorder(self) -> None:
        if self._recorder and self._recorder.poll() is None:
            self._recorder.terminate()

    def sensor_state(self) -> dict[str, Any]:
        try:
            state: dict[str, Any] = json.loads(self._status_file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            state = {"message": "", "frames": 0, "minutes_left": None, "sensors": []}
        state["running"] = self._recorder is not None and self._recorder.poll() is None
        state["busy"] = self.recording is not None and self.recording.is_alive()
        if state["running"]:
            state["message"] = self._broken
        elif self._recorder and self._recorder.returncode and not state["message"]:
            state["message"] = "The sensor programs could not start. The program's log says why"
        return state

    def listen(self) -> None:
        """Follow the live pipe. Each time the writer closes it, that drive is solved, saved and a new one awaited."""
        assert self.pipe is not None
        while not self.stopping.is_set():
            try:
                fd = open_pipe(self.pipe)
            except OSError as e:
                log.error("Cannot open the live input: %s", e)
                self.stopping.wait(5)
                continue
            try:
                self._live_drive(fd)
            except Exception:  # one bad drive must not end the service
                log.exception("The live drive failed")
                self.stopping.wait(1)
            finally:
                os.close(fd)

    def _live_drive(self, fd: int) -> None:
        name = time.strftime("live-%Y%m%d-%H%M%S")
        while (self.data / f"{name}.jsonl").exists():
            name += "b"
        session, recorder = Session(name, self.cfg), None
        message = ""
        try:
            for line in follow(fd, self.stopping):
                if recorder is None:
                    parse_header(line)
                    recorder = Recorder(self.data / f"{name}.jsonl")
                    self.sessions["live"] = session
                    self.count["live"] += 1
                    log.info("Live drive %s began", name)
                recorder.add(line)
                session.feed(line)
        except LogError as e:
            message = str(e)
            log.warning("The live drive ended early: %s", message)
            self.stopping.wait(1)
        finally:
            if recorder:
                recorder.close()
        if recorder is None:
            return
        session.finish(message)
        if session.state == "finished":
            write_file(self.data / "results" / name / "path.csv", session.path_csv())
            write_file(self.data / "results" / name / "summary.json", json.dumps(session.summary(), indent=2) + "\n")
        log.info("Live drive %s: %s", name, session.state)


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address: tuple[str, int], app: App, code: str | None) -> None:
        self.app, self.code = app, code
        self.cookie = secrets.token_urlsafe(32)
        self.guess_lock = threading.Lock()
        super().__init__(address, Handler)


class Handler(BaseHTTPRequestHandler):
    server: Server
    protocol_version = "HTTP/1.1"
    timeout = 30
    server_version = "rig-fusion"
    sys_version = ""

    def log_message(self, format: str, *args: Any) -> None:
        log.debug("%s %s", self.address_string(), format % args)

    def reply(self, body: bytes, kind: str, status: int = 200, extra: dict[str, str] | None = None) -> None:
        self.send_response(status)
        headers = {
            "Content-Type": f"{kind}; charset=utf-8",
            "Content-Length": str(len(body)),
            "Cache-Control": "no-store",
            "Content-Security-Policy": POLICY,
            "X-Content-Type-Options": "nosniff",
            "Referrer-Policy": "no-referrer",
        }
        for key, value in (headers | (extra or {})).items():
            self.send_header(key, value)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def answer(self, value: Any, status: int = 200, extra: dict[str, str] | None = None) -> None:
        self.reply(
            json.dumps(value, separators=(",", ":"), allow_nan=False).encode(), "application/json", status, extra
        )

    def allowed(self) -> bool:
        if (
            self.server.code is None
        ):  # this computer only; the check stops other websites reaching in through DNS tricks
            return (self.headers.get("Host") or "").rsplit(":", 1)[0] in ("127.0.0.1", "localhost")
        try:
            got = SimpleCookie(self.headers.get("Cookie", "")).get("rig")
        except CookieError:
            return False
        return got is not None and hmac.compare_digest(got.value.encode(), self.server.cookie.encode())

    def handle_request(self, action: Callable[[], None]) -> None:
        try:
            action()
        except Refused as e:
            self.answer({"error": str(e)}, e.status)
        except (ConfigError, LogError) as e:
            self.answer({"error": str(e)}, HTTPStatus.BAD_REQUEST)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            self.close_connection = True
        except Exception:
            log.exception("Request failed: %s", self.path)
            self.close_connection = True
            self.answer({"error": "Something went wrong on the server. Its log says more."}, 500)

    def do_GET(self) -> None:
        self.handle_request(self._get)

    do_HEAD = do_GET

    def do_POST(self) -> None:
        self.handle_request(self._post)

    def do_PUT(self) -> None:
        self.handle_request(self._put)

    def _need_access(self) -> None:
        if not self.allowed():
            self.close_connection = True
            raise Refused(HTTPStatus.UNAUTHORIZED, "This device needs the access code")

    def _get(self) -> None:
        url = urlsplit(self.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        if url.path in FILES:  # the page itself holds nothing private
            name, kind = FILES[url.path]
            return self.reply((resources.files("rig_fusion") / "web" / name).read_bytes(), kind)
        self._need_access()
        app, which = self.server.app, q.get("which", "replay")
        if url.path == "/api/status":
            return self.answer(app.status())
        if url.path == "/api/sensors":
            return self.answer(app.sensor_state())
        if url.path == "/api/check":
            return self.answer(check_log(read_lines(app.existing(q.get("drive")))))
        if url.path == "/api/session":
            session = app.session(which)
            numbers = [q.get("after", "0"), q.get("revision", "0")]
            if q.get("count") != str(app.count[which]):  # another drive: send it from the start
                numbers = ["0", "0"]
            if not all(re.fullmatch(r"\d{1,9}", n) for n in numbers):
                raise Refused(HTTPStatus.BAD_REQUEST, "after and revision must be whole numbers")
            return self.answer({"count": app.count[which], **session.snapshot(int(numbers[0]), int(numbers[1]))})
        if url.path in ("/api/path.csv", "/api/summary.json"):
            session, name = app.session(which), url.path.rsplit("/", 1)[1]
            text = session.path_csv() if name == "path.csv" else json.dumps(session.summary(), indent=2) + "\n"
            save = f'attachment; filename="{session.name.split(".")[0]}-{name}"'
            return self.reply(
                text.encode(),
                "text/csv" if name == "path.csv" else "application/json",
                200,
                {"Content-Disposition": save},
            )
        if url.path == "/api/settings.toml":
            save = 'attachment; filename="rig-fusion-settings.toml"'
            return self.reply(app.cfg.to_toml().encode(), "text/plain", 200, {"Content-Disposition": save})
        raise Refused(HTTPStatus.NOT_FOUND, "There is nothing here")

    def _length(self, most: int) -> int:
        text = self.headers.get("Content-Length") or ""
        self.close_connection = True  # unless the whole body is read
        if self.headers.get("X-Rig-Fusion") != "1":  # another website cannot send this header
            raise Refused(HTTPStatus.FORBIDDEN, "The request did not come from this page")
        if not re.fullmatch(r"\d{1,12}", text):
            raise Refused(HTTPStatus.LENGTH_REQUIRED, "The size of the upload is missing")
        if int(text) > most:
            raise Refused(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, f"The upload is larger than {most:,} bytes")
        return int(text)

    def _post(self) -> None:
        path = urlsplit(self.path).path
        size = self._length(MAX_BODY)
        raw = self.rfile.read(size)
        self.close_connection = False
        try:
            body = json.loads(raw or b"{}")
        except (ValueError, RecursionError) as e:
            raise Refused(HTTPStatus.BAD_REQUEST, "The request is not JSON") from e
        if not isinstance(body, dict):
            raise Refused(HTTPStatus.BAD_REQUEST, "The request must be an object")
        app = self.server.app
        if path == "/api/login":
            return self._login(body.get("code"))
        self._need_access()
        if path == "/api/run":
            app.run(body.get("drive"), body.get("speed", 0))
        elif path == "/api/stop":
            app.stop_replay()
        elif path == "/api/record":
            app.record()
        elif path == "/api/record/stop":
            app.stop_recorder()
        elif path == "/api/settings":
            app.save_settings(body)
        else:
            raise Refused(HTTPStatus.NOT_FOUND, "There is nothing here")
        return self.answer({"ok": True})

    def _login(self, code: Any) -> None:
        if self.server.code is None:
            return self.answer({"ok": True})
        given = re.sub(r"[^a-z0-9]", "", code.lower()) if isinstance(code, str) else ""
        with self.server.guess_lock:  # one try at a time, so guessing is hopeless
            if not hmac.compare_digest(given.encode(), self.server.code.replace("-", "").encode()):
                time.sleep(0.5)
                raise Refused(HTTPStatus.FORBIDDEN, "That code is not right")
        cookie = f"rig={self.server.cookie}; HttpOnly; SameSite=Strict; Path=/; Max-Age=2592000"
        return self.answer({"ok": True}, 200, {"Set-Cookie": cookie})

    def _put(self) -> None:
        """Receive a drive. It appears in the list only when it is complete and starts with a proper header."""
        size = self._length(MAX_UPLOAD)
        self._need_access()
        path = urlsplit(self.path).path
        name = unquote(path.removeprefix("/api/drives/"))
        if not path.startswith("/api/drives/") or not DRIVE_NAME.fullmatch(name) or name.startswith("demo."):
            raise Refused(
                HTTPStatus.BAD_REQUEST, "The file must be named like drive.jsonl, drive.jsonl.gz or drive.truth.csv"
            )
        target = self.server.app.data / name
        if target.exists():
            raise Refused(HTTPStatus.CONFLICT, f"There is already a file named {name}. Rename yours first.")
        ending = ".jsonl.gz" if name.endswith(".gz") else ".part"
        fd, temporary = tempfile.mkstemp(dir=self.server.app.data, prefix=".upload-", suffix=ending)
        part = Path(temporary)
        try:
            with os.fdopen(fd, "wb") as f:
                left = size
                while left and (block := self.rfile.read(min(left, 1 << 20))):
                    f.write(block)
                    left -= len(block)
            if left:
                raise Refused(HTTPStatus.BAD_REQUEST, "The upload was cut off")
            self.close_connection = False
            if name.endswith(".truth.csv"):
                read_truth(part.read_text(encoding="utf-8", errors="replace"))
            else:
                parse_header(next(read_lines(part), ""))
            try:
                os.link(part, target)  # unlike a rename, this never replaces a file
            except FileExistsError as e:
                raise Refused(HTTPStatus.CONFLICT, f"There is already a file named {name}") from e
        finally:
            part.unlink(missing_ok=True)
        self.answer({"ok": True}, HTTPStatus.CREATED)


def _access_code(data: Path) -> str:
    """The code other devices need. It is made once and kept, so phones stay connected after a restart."""
    file = data / "access-code"
    if file.exists():
        code = file.read_text(encoding="utf-8").strip()
        if len(code.replace("-", "")) >= 12 and re.fullmatch(r"[a-z0-9-]+", code):
            return code
    code = "-".join("".join(secrets.choice(LETTERS) for _ in range(4)) for _ in range(3))
    write_file(file, code + "\n", 0o600)
    return code


def _own_address() -> str:
    """This computer's address on the local network. Nothing is sent."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return str(s.getsockname()[0])
        except OSError:
            return socket.gethostname()


def serve(
    host: str, port: int, data: Path, pipe: Path | None, stop: threading.Event, sensors: Path | None = None
) -> int:
    if sensors and not sensors.exists():
        raise FileNotFoundError(2, "No such sensor settings or recording", str(sensors))
    app = App(data, pipe, sensors)
    local = host in ("127.0.0.1", "localhost")
    code = None if local else _access_code(data)
    server = Server((host, port), app, code)
    port = server.server_address[1]
    print(f"On this computer:   http://127.0.0.1:{port}/", flush=True)
    if code:
        print(f"On other devices:   http://{_own_address()}:{port}/\nAccess code:        {code}", flush=True)
    web = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True)
    web.start()
    listener = threading.Thread(target=app.listen) if pipe else None
    if listener:
        listener.start()
    while not stop.wait(1):
        pass
    log.info("Stopping")
    app.stopping.set()
    app.stop_replay()
    app.stop_recorder()
    if app.recording:
        app.recording.join()
    if listener:
        listener.join()  # a live drive is solved and saved first
    server.shutdown()
    server.server_close()
    return 0
