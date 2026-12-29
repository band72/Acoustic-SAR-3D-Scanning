"""From raw sensor data to a solved path: simulated recordings with known errors, on the command line and the web."""

import dataclasses
import json
import shutil
import signal
import subprocess
import sys
import threading
import time

import pytest

from rig_fusion.config import Config
from rig_fusion.session import Session, read_truth
from rig_sensors.raw import FILES
from rig_sensors.settings import Camera, Clock, Imu, Radar, Rtk, Settings
from test_program import ENV, serve, wait_for  # noqa: F401

pytest.importorskip("cv2")
from rig_sensors import record as recorder
from rig_sensors.check import check
from rig_sensors.simulate import Faults, simulate


def sensors(*args, **more):
    return subprocess.run(
        [sys.executable, "-m", "rig_sensors", *map(str, args)],
        env=ENV,
        text=True,
        capture_output=True,
        timeout=120,
        **more,
    )


def solved(lines, folder):
    s = Session("test", Config(), read_truth((folder / "truth.csv").read_text()))
    s.follow(lines, threading.Event())
    return s.summary()


def joined(folder, s=None):
    s = s or Settings.load(folder / "sensors.toml")
    return recorder.join_all(recorder.decode_all(folder, s), s, True)


def test_raw_data_becomes_a_path_within_a_centimeter(sensor_drive, tmp_path):
    r = sensors("convert", sensor_drive, "-o", tmp_path / "log.jsonl")
    assert r.returncode == 0 and "100 frames, 0 lost, 100 with an RTK position" in r.stderr
    head, *frames = map(json.loads, (tmp_path / "log.jsonl").read_text().splitlines())
    assert head["gps_pulses"] and head["simulated"] and len(head["origin"]) == 3
    assert [f["seq"] for f in frames] == list(range(100)) and min(len(f["radar"]) for f in frames) > 20
    assert (tmp_path / "log.truth.csv").read_text() == (sensor_drive / "truth.csv").read_text()
    got = solved((tmp_path / "log.jsonl").read_text().splitlines(), sensor_drive)
    assert got["error_finished"]["average_cm"] < 1 and got["error_finished"]["largest_cm"] < 3
    assert got["lost_scans"] == 0 and got["gyro_error_deg_per_s"] == pytest.approx(0.3, abs=0.05)


def test_faults_of_a_real_drive_do_not_bend_the_path(tmp_path):
    faults = Faults(missed_trigger=30, float_from=4, float_to=6.5, lost_pictures=(50, 51, 70))
    simulate(tmp_path / "raw", Settings(), 10, 2, faults)
    lines, joiner = joined(tmp_path / "raw")
    frames = {f["seq"]: f for f in map(json.loads, lines[1:])}
    assert len(frames) == 100 and joiner.pairs["radar"].slips == 1
    assert [n for n, f in frames.items() if not f["rtk"]] == list(range(40, 65))
    assert {n for n, f in frames.items() if not f["radar"]} == {30, 31, 32}  # one missed, two until sure of the count
    got = solved(lines, tmp_path / "raw")
    assert got["error_finished"]["average_cm"] < 2 and got["error_finished"]["largest_cm"] < 6
    c = check(tmp_path / "raw", Settings.load(tmp_path / "raw/sensors.toml"), Config())
    assert any("radar missed a pulse" in p for p in c.problems) and any("(float)" in p for p in c.problems)


def test_check_finds_wrong_mountings(sensor_drive, tmp_path):
    r = sensors("check", sensor_drive)
    assert r.returncode == 0 and "No problems found" in r.stdout
    real = Settings(
        rtk=Rtk(heading_offset_deg=5, antenna_ahead_cm=40),
        imu=Imu(up=[0.0, -1.0, 0.0]),
        radar=Radar(iq_swapped=True, turned_left_deg=2),
        camera=Camera(turned_left_deg=3, tilted_down_deg=4),
    )
    simulate(tmp_path / "raw", real, 14)
    origin = Settings.load(tmp_path / "raw/sensors.toml").rtk.origin
    assumed = Settings(rtk=Rtk(antenna_ahead_cm=40, origin=origin), camera=Camera(tilted_down_deg=4))
    for _ in range(4):  # as a person would: try the advice, and check again
        c = check(tmp_path / "raw", assumed, Config())
        if not c.advice:
            break
        tables = {}
        for name, value in c.advice.items():
            table, key = name.split(".")
            tables.setdefault(table, {})[key] = value
        assumed = dataclasses.replace(
            assumed, **{t: dataclasses.replace(getattr(assumed, t), **keys) for t, keys in tables.items()}
        )
    assert not c.problems and assumed.radar.iq_swapped
    assert assumed.rtk.heading_offset_deg == pytest.approx(5, abs=0.2) and assumed.imu.up[1] < -0.99
    assert assumed.radar.turned_left_deg == pytest.approx(2, abs=0.5)
    assert assumed.camera.turned_left_deg == pytest.approx(3, abs=0.5)


def test_live_recording_gives_the_same_frames_and_an_exact_copy(sensor_drive, tmp_path):
    r = sensors("record", "--replay", sensor_drive, "-o", tmp_path / "copy", "--status", tmp_path / "state.json")
    assert r.returncode == 0, r.stderr
    lines = r.stdout.splitlines()
    offline, _ = joined(sensor_drive)
    live = {f["seq"]: f for f in map(json.loads, lines[1:])}
    assert len(live) >= 99 and max(live) == 99  # the turn rate at the first pulse may not be known yet
    for f in map(json.loads, offline[1:]):
        assert f["seq"] not in live or f["radar"] == live[f["seq"]]["radar"], f["seq"]
    got = solved(lines, sensor_drive)
    assert got["error_finished"]["average_cm"] < 1 and got["bad_lines"] == 0
    for name in FILES.values():
        assert (tmp_path / "copy" / name).read_bytes() == (sensor_drive / name).read_bytes()
    state = json.loads((tmp_path / "state.json").read_text())
    assert state["running"] is False and state["message"] == "" and state["frames"] == len(live)
    assert "must" not in r.stderr and "ERROR" not in r.stderr


def test_a_stop_signal_ends_a_recording_whole(sensor_drive, tmp_path):
    command = [sys.executable, "-m", "rig_sensors", "record", "--replay", sensor_drive, "-o", tmp_path / "copy"]
    p = subprocess.Popen(command, env=ENV, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    lines = [p.stdout.readline() for _ in range(30)]
    p.send_signal(signal.SIGTERM)
    rest, messages = p.communicate(timeout=20)
    assert p.returncode == 0, messages
    lines += rest.splitlines()
    assert 30 <= len(lines) < 80 and all(json.loads(x) for x in lines)
    again = sensors("convert", tmp_path / "copy")  # the raw data up to there can be used
    assert again.returncode == 0 and len(again.stdout.splitlines()) >= len(lines) - 5
    assert " 0 lost" in again.stderr  # the pulse that was cut off at the end does not count


def test_sensors_that_are_not_there_are_named_and_tried_again(tmp_path):
    pytest.importorskip("serial")
    pytest.importorskip("spidev")
    s = Settings(
        clock=Clock(port=str(tmp_path / "no-board")),
        rtk=Rtk(port=str(tmp_path / "no-receiver")),
        imu=Imu(bus=99),
        radar=Radar(computer_ip="192.0.2.7"),
        camera=Camera(device=str(tmp_path / "no-camera")),
    )
    stop, state = threading.Event(), tmp_path / "state.json"
    got = []
    t = threading.Thread(target=lambda: got.append(recorder.record(s, None, None, print, stop, state)))
    t.start()
    try:
        words = ("no-board", "no-receiver", "spidev99", "192.0.2.7", "no-camera")
        wait_for(lambda: state.exists() and all(w in state.read_text() for w in words))
    finally:
        stop.set()
        t.join(20)
    assert got == ["No frames: the timing board sent no pulses"]


def test_a_crashed_sensor_program_ends_the_recording_with_a_message(sensor_drive, monkeypatch):
    real, killed = recorder.multiprocessing.get_context("spawn").Process.start, []

    def start(self):
        real(self)
        if self.name == "camera":
            killed.append(self)
            threading.Timer(4, self.kill).start()

    monkeypatch.setattr(recorder.multiprocessing.get_context("spawn").Process, "start", start)
    message = recorder.record(
        Settings.load(sensor_drive / "sensors.toml"), None, sensor_drive, lambda _: None, threading.Event()
    )
    assert message == "The camera program crashed" and killed


@pytest.mark.parametrize(("silent", "message"), [("imu", "the IMU gave no turn rate"), ("rtk", "never a fixed RTK")])
def test_the_reason_for_no_frames_is_given(silent, message, sensor_drive, tmp_path):
    shutil.copytree(sensor_drive, tmp_path / "raw", ignore=shutil.ignore_patterns("radar*", "camera*"))
    for part in (tmp_path / "raw").glob(FILES[silent] + "*"):
        part.write_bytes(b"")
    off = Settings(radar=Radar(enabled=False), camera=Camera(enabled=False))
    assert message in recorder.record(off, None, tmp_path / "raw", print, threading.Event())


def test_a_full_disk_is_noticed_before_the_drive(sensor_drive, tmp_path, monkeypatch):
    full = shutil.disk_usage(tmp_path)._replace(free=600_000_000)
    monkeypatch.setattr(recorder.shutil, "disk_usage", lambda _: full)
    message = recorder.record(Settings(), tmp_path / "new", None, print, threading.Event())
    assert "disk is almost full" in message


def test_wrong_use_gives_a_message_and_no_traceback(tmp_path):
    (tmp_path / "bad.toml").write_text("[radar]\nloops = 3\n")
    (tmp_path / "empty").mkdir()
    for args in (
        ["convert", tmp_path / "none"],
        ["convert", tmp_path / "empty"],
        ["check", tmp_path / "empty"],
        ["record", "--replay", tmp_path / "empty", "--no-raw"],
        ["settings", "-c", tmp_path / "bad.toml"],
        ["lens", tmp_path / "bad.toml"],
        ["watch", "lidar"],
    ):
        r = sensors(*args)
        assert r.returncode == 2 and "Traceback" not in r.stderr and r.stderr, args
    assert Settings.from_mapping({}) == Settings()


# ---------- the web page's side ----------
def test_a_drive_is_recorded_from_the_web(serve, sensor_drive, tmp_path):  # noqa: F811
    client = serve("--sensors", sensor_drive)

    def ask(method, path, body=None):
        return client.ask(method, path, body)[:2]

    assert ask("GET", "/api/status")[1]["sensors"] is True
    assert ask("GET", "/api/sensors")[1]["running"] is False
    assert ask("POST", "/api/record", {})[0] == 200
    assert ask("POST", "/api/record", {})[0] == 409
    state = wait_for(lambda: (s := ask("GET", "/api/sensors")[1])["frames"] > 20 and s)
    assert state["running"] and [x["name"] for x in state["sensors"]] == ["clock", "rtk", "imu", "radar", "camera"]
    assert all(x["good"] for x in state["sensors"]), state
    assert ask("POST", "/api/record/stop", {})[0] == 200
    state = wait_for(lambda: not (s := ask("GET", "/api/sensors")[1])["busy"] and s)
    assert not state["running"] and state["message"] == ""
    (raw,) = (tmp_path / "data/recordings").iterdir()
    assert {p.name for p in raw.iterdir()} >= {*FILES.values(), "sensors.toml"}
    names = [d["name"] for d in ask("GET", "/api/status")[1]["drives"]]
    assert len(names) == 2  # the demo and the drive just made
    time.sleep(1)  # recordings are named by the second
    assert ask("POST", "/api/record", {})[0] == 200  # and once more


def test_without_sensors_nothing_can_be_recorded(serve):  # noqa: F811
    code, data, _ = serve().ask("POST", "/api/record", {})
    assert code == 404 and "--sensors" in str(data)
