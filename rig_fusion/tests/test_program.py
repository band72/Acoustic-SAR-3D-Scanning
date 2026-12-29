"""The program as Linux runs it: exit codes, pipes, signals, the web server and who may use it."""

import http.client
import json
import os
import re
import signal
import stat
import subprocess
import sys
import time
from pathlib import Path

import pytest

SRC = str(Path(__file__).resolve().parents[1] / "src")
ENV = os.environ | {"PYTHONPATH": SRC, "PYTHONDONTWRITEBYTECODE": "1"}


def program(*args, **more):
    return subprocess.Popen([sys.executable, "-m", "rig_fusion", *map(str, args)], env=ENV, text=True, **more)


def result(*args, **more):
    return subprocess.run(
        [sys.executable, "-m", "rig_fusion", *map(str, args)],
        env=ENV,
        text=True,
        capture_output=True,
        timeout=60,
        **more,
    )


def wait_for(test, seconds=20):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if got := test():
            return got
        time.sleep(0.05)
    raise AssertionError("It took too long")


def test_run_saves_results(tmp_path):
    r = result("run", "demo", "-o", tmp_path / "out", "--json")
    assert r.returncode == 0 and json.loads(r.stdout)["error_finished"]["average_cm"] < 1
    assert (tmp_path / "out/path.csv").read_text().startswith("t_s,x_cm,y_cm,heading_deg\n0.000,")
    assert sorted(p.name for p in (tmp_path / "out").iterdir()) == ["path.csv", "summary.json"]


def test_wrong_use_gives_a_message_and_no_traceback(tmp_path):
    (tmp_path / "bad.jsonl").write_text("hello\n")
    (tmp_path / "bad.toml").write_text("rtk_cm = -1\n")
    for args in (
        ["run", tmp_path / "none.jsonl"],
        ["check", tmp_path / "bad.jsonl"],
        ["run", "demo", "-c", tmp_path / "bad.toml"],
    ):
        r = result(*args)
        assert r.returncode == 2 and "ERROR" in r.stderr and "Traceback" not in r.stderr
    assert result("run", tmp_path / "bad.jsonl").returncode == 1


def test_live_stops_cleanly_on_sigterm_and_the_record_can_be_run_again(tmp_path, demo_lines):
    p = program(
        "live",
        "-o",
        tmp_path / "out",
        "--record",
        tmp_path / "copy.jsonl",
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    p.stdin.write("\n".join(demo_lines[:71]) + "\n")
    p.stdin.flush()
    lines = [json.loads(p.stdout.readline()) for _ in range(70)]
    assert lines[-1]["seq"] == 69 and abs(lines[-1]["y_cm"]) < 50
    p.send_signal(signal.SIGTERM)
    _, messages = p.communicate(timeout=20)
    assert p.returncode == 0, messages
    assert json.loads((tmp_path / "out/summary.json").read_text())["scans"] == 70
    assert result("run", tmp_path / "copy.jsonl").returncode == 0


def test_live_saves_the_drive_when_the_reader_goes_away(tmp_path, demo_lines):
    p = program("live", "-o", tmp_path / "out", stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    p.stdout.close()
    try:
        p.stdin.write("\n".join(demo_lines) + "\n")
        p.stdin.close()
    except BrokenPipeError:
        pass
    assert p.wait(20) == 1
    p.stderr.close()
    assert (tmp_path / "out/path.csv").exists()


class Client:
    def __init__(self, port, cookie=""):
        self.port, self.cookie = port, cookie

    def ask(self, method, path, body=None, host=None, own=True, raw=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        headers = {"X-Rig-Fusion": "1"} if own else {}
        if self.cookie:
            headers["Cookie"] = self.cookie
        if host:
            headers["Host"] = host
        data = raw if raw is not None else None if body is None else json.dumps(body)
        c.request(method, path, data, headers)
        r = c.getresponse()
        text = r.read()
        c.close()
        kind = r.headers.get("Content-Type", "")
        return (
            r.status,
            json.loads(text)
            if "json" in kind and "attachment" not in r.headers.get("Content-Disposition", "")
            else text,
            r.headers,
        )


@pytest.fixture
def serve(tmp_path):
    running = []

    def start(*args):
        p = program(
            "serve", "--port", 0, "--data", tmp_path / "data", *args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
        )
        running.append(p)
        client = Client(int(re.search(r":(\d+)/", p.stdout.readline())[1]))
        client.process = p
        client.code = None
        if "--host" in args:
            p.stdout.readline()
            client.code = p.stdout.readline().split()[-1]
        return client

    yield start
    for p in running:
        p.terminate()
        assert p.wait(20) == 0
        p.stdout.close()


def finished(client, which="replay"):
    def look():
        status, got, _ = client.ask("GET", f"/api/session?which={which}")
        return got if status == 200 and got["summary"]["state"] == "finished" else None

    return wait_for(look)


def test_run_a_drive_in_the_browser_api(serve, tmp_path, demo_lines):
    c = serve()
    status, page, headers = c.ask("GET", "/")
    assert (
        status == 200
        and b"<title>Rig fusion</title>" in page
        and "script-src 'self'" in headers["Content-Security-Policy"]
    )
    assert c.ask("GET", "/api/session")[0] == 404
    assert c.ask("POST", "/api/run", {"drive": "demo", "speed": 0})[0] == 200
    got = finished(c)
    assert got["count"] == 1 and len(got["path"]["poses"]) == 130 and got["summary"]["error_finished"]["average_cm"] < 1
    assert c.ask("GET", "/api/session?count=1&after=130&revision=99")[1]["scans"] == []
    assert c.ask("GET", "/api/path.csv")[1].count(b"\n") == 131

    raw = ("\n".join(demo_lines) + "\n").encode()
    assert c.ask("PUT", "/api/drives/mine.jsonl", raw=raw)[0] == 201
    assert c.ask("PUT", "/api/drives/mine.jsonl", raw=raw)[0] == 409  # never replaces a file
    assert c.ask("GET", "/api/check?drive=mine.jsonl")[1]["frames"] == 130
    assert c.ask("GET", "/api/status")[1]["drives"][0]["name"] == "mine.jsonl"
    for name in ("..%2Fescape.jsonl", "a%2Fb.jsonl", ".hidden.jsonl", "x.txt", "demo.jsonl", "a%00.jsonl"):
        assert c.ask("PUT", f"/api/drives/{name}", raw=raw)[0] == 400, name
    assert c.ask("PUT", "/api/drives/bad.jsonl", raw=b"hello")[0] == 400
    assert c.ask("PUT", "/api/drives/bad.jsonl.gz", raw=b"hello")[0] == 400
    assert [p.name for p in (tmp_path / "data").iterdir()] == ["mine.jsonl"]  # nothing half-finished is left

    values = {s["name"]: s["value"] for s in c.ask("GET", "/api/status")[1]["settings"]}
    assert c.ask("POST", "/api/settings", values | {"rtk_cm": 3})[0] == 200
    assert c.ask("POST", "/api/settings", values | {"rtk_cm": -1})[0] == 400
    assert b"rtk_cm = 3" in c.ask("GET", "/api/settings.toml")[1]


def test_playing_can_be_stopped_and_started_again(serve):
    c = serve()
    c.ask("POST", "/api/run", {"drive": "demo", "speed": 1})
    wait_for(lambda: len(c.ask("GET", "/api/session")[1].get("scans", [])) > 3)
    assert c.ask("POST", "/api/stop")[0] == 200
    got = c.ask("GET", "/api/session")[1]
    assert got["summary"]["message"] == "Stopped early" and got["summary"]["scans"] < 100
    c.ask("POST", "/api/run", {"drive": "demo", "speed": 0})
    assert finished(c)["count"] == 2


def test_strangers_are_refused(serve, tmp_path):
    c = serve()
    assert c.ask("GET", "/api/status", host="evil.example")[0] == 401  # DNS rebinding
    assert c.ask("POST", "/api/run", {"drive": "demo"}, own=False)[0] == 403  # a form on another website
    for path in (
        "/api/check?drive=../x.jsonl",
        "/api/check?drive=/etc/passwd",
        "/api/check",
        "/api/session?after=-1&count=0",
    ):
        assert c.ask("GET", path)[0] in (400, 404), path
    assert c.ask("GET", "/../pyproject.toml")[0] in (401, 404)
    assert c.ask("POST", "/api/settings", raw=b"[" * 60000)[0] == 400


def test_other_devices_need_the_code(serve, tmp_path):
    c = serve("--host", "0.0.0.0")
    assert stat.S_IMODE((tmp_path / "data/access-code").stat().st_mode) == 0o600
    assert c.ask("GET", "/")[0] == 200
    for method, path in (
        ("GET", "/api/status"),
        ("GET", "/api/path.csv"),
        ("POST", "/api/run"),
        ("PUT", "/api/drives/a.jsonl"),
    ):
        assert c.ask(method, path, None if method == "GET" else {})[0] == 401, path
    assert c.ask("POST", "/api/login", {"code": "aaaa-bbbb-cccc"})[0] == 403
    status, _, headers = c.ask("POST", "/api/login", {"code": c.code.upper().replace("-", " ")})
    assert status == 200 and "HttpOnly" in headers["Set-Cookie"] and "SameSite=Strict" in headers["Set-Cookie"]
    c.cookie = headers["Set-Cookie"].split(";")[0]
    assert c.ask("GET", "/api/status")[0] == 200
    c.cookie = "rig=wrong"
    assert c.ask("GET", "/api/status")[0] == 401


def test_live_service_takes_one_drive_after_another(serve, tmp_path, demo_lines):
    pipe = tmp_path / "frames"
    os.mkfifo(pipe)
    c = serve("--input", pipe)
    for n in (1, 2):
        pipe.write_text("\n".join(demo_lines) + "\n")
        wait_for(lambda n=n: c.ask("GET", "/api/session?which=live")[1].get("count") == n)
        assert finished(c, "live")["summary"]["scans"] == 130
        wait_for(lambda n=n: len(list((tmp_path / "data/results").glob("*/summary.json"))) == n)
    fd = os.open(pipe, os.O_WRONLY)  # a drive that is under way when the service stops
    os.write(fd, ("\n".join(demo_lines[:51]) + "\n").encode())
    wait_for(lambda: c.ask("GET", "/api/session?which=live")[1]["summary"].get("scans") == 50)
    c.process.terminate()
    assert c.process.wait(20) == 0
    os.close(fd)
    saved = [json.loads(p.read_text())["scans"] for p in (tmp_path / "data/results").glob("*/summary.json")]
    assert sorted(saved) == [50, 130, 130]
    assert len(list((tmp_path / "data").glob("live-*.jsonl"))) == 3
