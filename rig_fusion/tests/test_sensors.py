"""The sensor programs, one by one: their decoders, and the devices they talk to, played by stand-ins."""

import dataclasses
import math
import os
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

from rig_fusion.config import ConfigError
from rig_sensors import devices, rtk, simulate
from rig_sensors.clock import ClockDecoder, ClockRestarted, Pairer, PulseClock, Tick
from rig_sensors.imu import ImuDecoder, Turn, TurnRates
from rig_sensors.raw import Chunk, RawWriter, read_raw
from rig_sensors.settings import Camera, Clock, Imu, Radar, Rtk, Settings
from test_program import ENV

pytest.importorskip("cv2")
from rig_sensors.camera import CameraDecoder, Lens, calibrate_lens, cv2, to_gray
from rig_sensors.radar import C, Profile, RadarDecoder

ROOT = Path(__file__).resolve().parents[2]


# ---------- settings and raw files ----------
def test_settings_survive_a_round_trip_and_mistakes_are_named(tmp_path):
    s = Settings(rtk=Rtk(port='/dev/a "b"\\c', antenna_ahead_cm=12.5), camera=Camera(enabled=False))
    (tmp_path / "s.toml").write_text(s.to_toml())
    assert Settings.load(tmp_path / "s.toml") == s and s.sensors == ["clock", "rtk", "imu", "radar"]
    for table, wrong in (
        ("radar", {"samples": 1.5}),
        ("rtk", {"origin": [1, 2]}),
        ("imu", {"up": [0, 0, 0]}),
        ("camera", {"x": 1}),
    ):
        with pytest.raises(ConfigError, match=table):
            Settings.from_mapping({table: wrong})
    with pytest.raises(ConfigError, match="lidar"):
        Settings.from_mapping({"lidar": {}})


def test_raw_files_give_back_the_same_bytes_and_survive_a_power_cut(tmp_path):
    w, sent = RawWriter(tmp_path, "radar"), [Chunk(1.5 + i, os.urandom(50 + i), i, i / 100) for i in range(4)]
    for c in sent:
        w.add(c)
    w.close()
    assert list(read_raw(tmp_path, "radar")) == sent
    data = (tmp_path / "radar.bin").read_bytes()
    (tmp_path / "radar.bin").write_bytes(data[:-5])
    assert list(read_raw(tmp_path, "radar")) == sent[:3]
    index = tmp_path / "radar.bin.csv"
    index.write_text(index.read_text()[:-20])
    assert list(read_raw(tmp_path, "radar")) == sent[:3]


# ---------- clock ----------
def ticks(seconds, rate=10, late=lambda: 0.0005, skip=(), host=100.0, board=7.0, drift=1 + 40e-6):
    for n in range(seconds * rate):
        if n // rate in skip:
            continue
        t = n / rate
        for second in (True, False) if n % rate == 0 else (False,):
            yield Tick(host + t + late(), second, board + t * drift)


def test_the_clock_keeps_its_numbers_through_jitter_and_lost_gps_seconds():
    rng, clock = np.random.default_rng(1), PulseClock(10)
    for k in ticks(30, late=lambda: 0.0003 + rng.exponential(0.002), skip=(4, 5, 11)):
        clock.feed(k)
    # In the first second few lines have come, so the smallest delay is not known as well: 5 ms, later 2 ms
    for t, off in ((0.31, 0.05), (3.9, 0.02), (7.25, 0.02), (20.0, 0.02), (29.95, 0.02)):
        assert clock.number(100 + t) == pytest.approx(t * 10, abs=off)
    assert clock.number(90) is None and clock.number(140) is None
    with pytest.raises(ClockRestarted):
        clock.feed(Tick(131, True, 0.5))


def test_clock_lines_may_be_cut_anywhere():
    text, d = b"# hello\r\nS,0,1000000\r\nT,0,1000001\r\nrubbish\r\nT,1,1100001\r\n", ClockDecoder()
    got = [k for i in range(0, len(text), 5) for k in d.feed(Chunk(1.0, text[i : i + 5]))]
    assert [(k.second, k.board) for k in got] == [(True, 1.0), (False, 1.000001), (False, 1.100001)] and d.bad == 1


def test_a_missed_trigger_never_puts_a_scan_at_the_wrong_pulse():
    clock = PulseClock(10)
    for k in ticks(10):
        clock.feed(k)
    pair, got = Pairer("Radar"), []
    seen = [n for n in range(60) if n != 25]  # the radar did not see pulse 25 and keeps counting without it
    for count, n in enumerate(seen):
        late = 0.09 if n == 40 else 0.004  # and once the computer was busy
        got.append((n, pair.pulse(clock, 100 + n / 10 + late, count)))
    assert all(p in (n, None) for n, p in got)
    assert pair.dropped == 3 and pair.slips == 1


# ---------- RTK ----------
def sbf(kind=4, attitude=2, lat=0.8, lon=0.2, height=100.0, heading=90.0, pitch=0.0, gps=1e9):
    pvt = rtk.PVT_BODY.pack(kind, 0, lat, lon, height) + bytes(55)
    return simulate.block(4007, gps, pvt) + simulate.block(
        5938, gps, rtk.ATTITUDE_BODY.pack(20, 0, attitude, 0, heading, pitch, 0.0)
    )


def test_sbf_header_and_checksum_follow_the_reference_guide():
    import binascii

    assert binascii.crc_hqx(b"123456789", 0) == 0x31C3  # published check value of this CRC with seed 0
    b = sbf()
    assert (
        b[:2] == b"$@"
        and struct.unpack_from("<H", b, 4)[0] & 0x1FFF == 4007
        and struct.unpack_from("<H", b, 6)[0] % 4 == 0
    )


def test_rtk_survives_noise_and_uses_only_fixed_solutions():
    good = sbf()
    broken = bytearray(sbf(gps=1e9 + 1))
    broken[40] ^= 1
    data = (
        b"$@$@junk$"
        + good
        + bytes(broken)
        + b"$@\xff\xff\xff\xff\xff\xff"
        + sbf(kind=5, gps=1e9 + 2)
        + sbf(attitude=1, gps=1e9 + 3)
    )
    for size in (1, 7, len(data)):
        d = rtk.RtkDecoder(Rtk())
        got = [f for i in range(0, len(data), size) for f in d.feed(Chunk(5.0, data[i : i + size]))]
        fine = [f for f in got if f.pose]
        assert [f.gps for f in fine] == [1e9]
        assert {f.kind for f in got if not f.pose} == {"none", "float", "fixed, no heading"}


def test_rtk_moves_the_position_from_the_antenna_to_the_origin():
    # Facing south, the antenna 2 m ahead of the origin and 0.5 m to the left: that is 2 m south and 0.5 m east of it
    cfg = Rtk(antenna_ahead_cm=200, antenna_left_cm=50, origin=[math.degrees(0.8), math.degrees(0.2), 100.0])
    (got,) = rtk.RtkDecoder(cfg).feed(Chunk(0, sbf(heading=180)))
    assert got.pose == pytest.approx((-0.5, 2.0, -math.pi / 2), abs=1e-6)
    # Ten metres north, by the earth's radius of curvature there
    m = 6378137 * (1 - 6.69437999014e-3) / (1 - 6.69437999014e-3 * math.sin(0.8) ** 2) ** 1.5 + 100
    (got,) = rtk.RtkDecoder(dataclasses.replace(cfg, antenna_ahead_cm=0, antenna_left_cm=0)).feed(
        Chunk(0, sbf(lat=0.8 + 10 / m))
    )
    assert got.pose == pytest.approx((0, 10, 0), abs=1e-4)
    # On a slope of 5 degrees, nose up, an antenna 1.5 m high leans 13 cm back
    (got,) = rtk.RtkDecoder(Rtk(antenna_up_cm=150, origin=cfg.origin)).feed(Chunk(0, sbf(pitch=5)))
    assert got.pose[0] == pytest.approx(1.5 * math.sin(math.radians(5)), abs=1e-6)


@pytest.mark.parametrize("late", [0.005, 0.05, 0.3, 0.7])
def test_the_gps_second_is_found_for_any_likely_delay(late):
    clock, label = PulseClock(10), rtk.GpsLabel()
    for k in ticks(5):
        clock.feed(k)
    for i in range(20):
        label.add(rtk.Fix(100 + i / 20 + late, 5000 + i / 20, "fixed", None), clock)
    assert label.start == 5000 and label.pulse(rtk.Fix(0, 5001.3, "fixed", None), 10) == pytest.approx(13)


# ---------- IMU ----------
class FakeImu:
    """An ICM-42688-P as far as the program uses it."""

    def __init__(self, identity=0x47):
        self.registers = {0x75: identity, 0x4F: 0x06, 0x50: 0x06, 0x52: 0x11, 0x4E: 0}
        self.reading = struct.pack(">7h", 0, 0, 0, 8192, 0, 0, 1310)  # 1 g up, 10 deg/s

    def xfer2(self, data):
        at = data[0] & 0x7F
        if not data[0] & 0x80:
            self.registers[at] = data[1]
            return [0, 0]
        if at == 0x1D:
            on = self.registers[0x4E] == 0x0F
            return [0, *(self.reading if on else struct.pack(">7h", *[-32768] * 7))][: len(data)]
        return [0, self.registers.get(at, 0)]


def test_the_imu_is_set_up_and_read_at_its_pace():
    chip, stop, got, d = FakeImu(), threading.Event(), [], ImuDecoder(Imu())
    for c in devices.read_imu(chip, 200, stop):
        got += d.feed(c)
        if len(got) == 60:
            stop.set()
    assert chip.registers[0x4F] == 0x66 and got[0].rate == pytest.approx(math.radians(10)) and got[0].accel == (0, 0, 1)
    assert np.median(np.diff([x.t for x in got])) == pytest.approx(0.005, rel=0.1)
    with pytest.raises(devices.SensorError, match="0x68"):
        next(devices.read_imu(FakeImu(0x68), 200, threading.Event()))


def test_a_tilted_imu_still_gives_the_turn_seen_from_above():
    (got,) = ImuDecoder(Imu(up=[0, -1, 0])).feed(Chunk(0, struct.pack(">7h", 0, 0, -8192, 0, 0, -1310, 0)))
    assert got == Turn(0, pytest.approx(math.radians(10)), (0, -10, 0), (0, -1, 0))
    assert not list(ImuDecoder(Imu()).feed(Chunk(0, struct.pack(">7h", 0, 0, 0, 0, 0, 0, -32768))))


def test_averaged_turn_rates_keep_the_whole_angle():
    turns, rng = TurnRates(), np.random.default_rng(1)
    n = np.sort(rng.uniform(-2, 52, 1100))  # uneven steps, in pulse numbers
    for x in n:
        turns.add(x, math.sin(x / 5))
    got = [turns.at(p, 10) for p in range(50)]
    assert sum(got) == pytest.approx(5 * (math.cos(-0.1) - math.cos(49.5 / 5)), abs=2e-3)
    gap = TurnRates()
    for x in (0, 1, 2, 6, 7):
        gap.add(x, 1.0)
    assert [gap.at(p, 10) for p in (1, 2, 5, 9)] == [pytest.approx(1), None, None, None]


# ---------- radar ----------
def test_radar_settings_match_the_script_that_sets_up_the_radar():
    lua = dict(
        re.findall(r"^([A-Z_]+)\s*=\s*([\d.]+)", (ROOT / "simulations/awr2243_path_tracking.lua").read_text(), re.M)
    )
    r = Radar()
    names = {
        "START_GHZ": r.start_ghz,
        "SLOPE_MHZ_US": r.slope_mhz_us,
        "IDLE_US": r.idle_us,
        "ADC_START_US": r.adc_start_us,
    }
    names |= {"RAMP_END_US": r.ramp_end_us, "ADC_SAMPLES": r.samples, "SAMPLE_KSPS": r.sample_ksps, "LOOPS": r.loops}
    assert {k: float(lua[k]) for k in names} == names
    assert float(lua["PULSE_MS"]) == 1000 / Clock().rate_hz > float(lua["FRAME_MS"])
    assert float(lua["ADC_START_US"]) + r.samples / r.sample_ksps * 1e3 < r.ramp_end_us
    p = Profile.of(r)
    assert (
        p.frame_bytes == 1 << 20
        and p.farthest == pytest.approx(60, abs=0.2)
        and p.range_step == pytest.approx(0.234, abs=1e-3)
    )
    assert p.fastest == pytest.approx(12.1, abs=0.1) and p.speed_step == pytest.approx(0.19, abs=2e-3)


def echoes(cfg, targets, noise=12.0):
    """Samples from exact path lengths. targets: distance, direction in degrees, speed away, strength."""
    p, rng = Profile.of(cfg), np.random.default_rng(1)
    t = (np.arange(p.loops * 2) - p.loops) * p.chirp
    n = np.arange(p.samples) / p.rate
    out = np.zeros((p.loops * 2, p.samples, 4), complex)
    first_hz = C / p.wave - p.slope * p.samples / 2 / p.rate
    for r, deg, v, size in targets:
        for rx in range(4):
            right = rx * p.wave / 2 + (np.arange(p.loops * 2) % 2) * 2 * p.wave  # the row runs to the right
            path = 2 * (r + v * t) + right * math.sin(math.radians(deg))
            out[:, :, rx] += size * np.exp(2j * np.pi * (path[:, None] / C) * (first_hz + p.slope * n))
    data = np.stack([out.real, out.imag], axis=2) + rng.normal(0, noise, (*out.shape[:2], 2, 4))
    return np.rint(data).astype("<i2").tobytes()


def test_radar_finds_distance_direction_and_speed():
    cfg = Radar()
    targets = [
        (8.0, 0, -7.3, 300),
        (15.5, 35, 2.45, 150),
        (31.2, -50, -11.0, 100),
        (50.0, 10, 0.0, 60),
        (22.0, 28, -5, 90),
        (22.0, -28, -5, 90),
    ]
    (scan,) = RadarDecoder(cfg).feed(Chunk(0, echoes(cfg, targets)))
    for r, deg, v, _ in targets:
        off = np.abs(scan.points - [r, math.radians(deg), v]) / [0.04, math.radians(1), 0.02]
        assert off.max(axis=1).min() < 1, (r, deg, v)
    assert len(scan.points) <= len(targets) + 4  # hardly any points where nothing is


def test_radar_settings_undo_how_the_radar_is_mounted():
    data, plain = echoes(Radar(), [(12.0, 20, -4, 200)]), Radar()

    def look(**k):
        return next(RadarDecoder(dataclasses.replace(plain, **k)).feed(Chunk(0, data))).points[0]

    r, a, v = look()
    assert look(mirrored=True) == pytest.approx([r, -a, v])
    assert look(turned_left_deg=10, range_offset_cm=50, speed_scale=1.01) == pytest.approx(
        [r - 0.5, a + math.radians(10), v * 1.01]
    )
    swapped = np.frombuffer(data, "<i2").reshape(-1, 2, 4)[:, ::-1].tobytes()
    (scan,) = RadarDecoder(Radar(iq_swapped=True)).feed(Chunk(0, swapped))
    assert scan.points[0] == pytest.approx([r, a, v])
    d = RadarDecoder(plain)
    assert (
        not len(next(d.feed(Chunk(0, data, lost=0.2))).points)
        and not len(next(d.feed(Chunk(0, data[:-8]))).points)
        and d.unused == 2
    )


def packets(data, start=0):
    for n, i in enumerate(range(0, len(data), devices.PACKET)):
        yield struct.pack("<I", n + 1) + (start + i).to_bytes(6, "little") + data[i : i + devices.PACKET]


def test_packets_become_scans_in_any_order_and_gaps_are_counted():
    size, data = 10_000, os.urandom(30_000)
    build, all_ = devices.ScanBuilder(size), list(packets(data))
    all_[2], all_[3] = all_[3], all_[2]
    del all_[9]  # belongs to the second scan
    got = [c for i, p in enumerate(all_) for c in build.add(i, p)] + list(build.finish())
    assert [c.count for c in got] == [0, 1, 2] and got[0].data == data[:size] and got[2].data == data[2 * size :]
    assert got[1].lost == pytest.approx(devices.PACKET / size) and got[1].data != data[size : 2 * size]


class FakeCard(threading.Thread):
    """A DCA1000 with a radar that is already running, so that the first recording begins in the middle of a scan."""

    def __init__(self, scans, busy, every=0.04):
        super().__init__(daemon=True)
        self.busy = busy
        self.commands, self.scans, self.every = [], scans, every
        self.config = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.config.bind(("127.0.0.1", 0))
        self.data = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.over = threading.Event()

    def answer(self, wait):
        if select.select([self.config], [], [], wait)[0]:
            got, who = self.config.recvfrom(100)
            self.commands.append(got)
            self.config.sendto(got[:4] + b"\0\0" + got[-2:], who)

    def run(self):
        while not self.over.is_set() and not (self.commands and self.commands[-1][2] == 5):
            self.answer(0.1)
        rest, first = b"", True
        position = number = 0
        for scan in self.scans:
            if self.over.is_set():
                return
            rest += scan[len(scan) // 2 :] if first else scan
            if first and self.busy:  # the computer finds half a scan and the next one without a pause between them
                first = False
                continue
            first = False
            if self.commands[-1][2] != 5:  # stopped: nothing leaves the card
                rest = b""
            while len(rest) >= devices.PACKET:  # only full packets leave the card
                number += 1
                self.data.sendto(
                    struct.pack("<I", number) + position.to_bytes(6, "little") + rest[: devices.PACKET], self.to
                )
                position, rest = position + devices.PACKET, rest[devices.PACKET :]
            end, before = time.monotonic() + self.every, len(self.commands)
            while (left := end - time.monotonic()) > 0:
                self.answer(left)
            if len(self.commands) > before:  # stopped and started again
                rest, position, number = b"", 0, 0
        while not self.over.is_set():
            self.answer(0.1)


@pytest.mark.parametrize("busy", [False, True])
def test_the_capture_card_is_set_up_and_a_start_in_mid_scan_is_noticed(busy, monkeypatch):
    cfg = Radar(computer_ip="127.0.0.1", card_ip="127.0.0.1", loops=16, samples=64)
    size, rng = Profile.of(cfg).frame_bytes, np.random.default_rng(1)
    scans = [rng.bytes(size) for _ in range(12)]
    card = FakeCard(scans, busy)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as q:
        s.bind(("127.0.0.1", 0))
        q.bind(("127.0.0.1", 0))
        ports = q.getsockname()[1], s.getsockname()[1]
    card.to = ("127.0.0.1", ports[1])
    real = devices.CaptureCard

    def make(cfg, port):
        made = real(cfg, port)
        made._to = card.config.getsockname()
        return made

    monkeypatch.setattr(devices, "CaptureCard", make)
    card.start()
    stop, got = threading.Event(), []
    for c in devices.radar_chunks(cfg, stop, ports):
        got.append(c)
        if len(got) == 6:
            stop.set()
    card.over.set()
    codes = [c[2] for c in card.commands]
    assert codes == [9, 3, 11, 5, 6, 5, 6]  # connect, two set-ups, start, stop, start again, stop
    assert card.commands[1] == bytes.fromhex("5aa50300060001010102031eaaee")
    assert card.commands[2] == bytes.fromhex("5aa50b000600c005350c0000aaee")
    tail = size - devices.PACKET  # the card keeps back the last bytes of a scan
    assert [c.count for c in got] == list(range(6)) and all(c.lost == 0 for c in got)
    begin = next(i for i, scan in enumerate(scans) if scan[:tail] == got[0].data[:tail])
    assert 1 <= begin <= 4 and all(c.data[:tail] == scans[begin + i][:tail] for i, c in enumerate(got))


def test_a_radar_with_another_profile_is_named():
    cfg = Radar(computer_ip="127.0.0.1", loops=16, samples=64)
    size, sent = Profile.of(cfg).frame_bytes, []

    class Card:
        def send(self, code):
            sent.append(code)

    ours, theirs = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    ours.bind(("127.0.0.1", 0))
    over = threading.Event()

    def radar():  # scans of three quarters of the size
        position = 0
        while not over.wait(0.03):
            for _ in range(size * 3 // 4 // devices.PACKET):
                packet = bytes(4) + position.to_bytes(6, "little") + bytes(devices.PACKET)
                theirs.sendto(packet, ours.getsockname())
                position += devices.PACKET

    t = threading.Thread(target=radar, daemon=True)
    t.start()
    try:
        with pytest.raises(devices.SensorError, match="Load the profile"):
            list(devices._scans(Card(), ours, size, threading.Event()))
    finally:
        over.set()
        t.join()
        ours.close()
        theirs.close()
    assert sent.count(devices.RECORD_START) >= 10


def test_a_silent_capture_card_gives_a_clear_message():
    with pytest.raises(devices.SensorError, match="does not have the address"):
        next(devices.radar_chunks(Radar(computer_ip="192.0.2.7"), threading.Event()))


# ---------- camera ----------
CAMERA = Camera(size=[640, 400], focal=[500.0, 500.0], center=[320.0, 200.0])


def test_the_lens_gives_directions_for_any_mounting():
    k = np.array([[500.0, 0, 320], [0, 500, 200], [0, 0, 1]])
    cfg = dataclasses.replace(
        CAMERA, distortion=[-0.2, 0.05, 0.001, -0.001, 0.0], turned_left_deg=5, tilted_down_deg=-8, rolled_right_deg=3
    )
    lens, spots = Lens(cfg), np.array([[10, 2, 1.0], [10, -3, 0.5], [20, 0, 3]])  # ahead, left, up
    pixels, _ = cv2.projectPoints(spots @ lens.turn, np.zeros(3), np.zeros(3), k, np.array(cfg.distortion))
    assert lens.bearings(pixels.reshape(-1, 2)) == pytest.approx(np.arctan2(spots[:, 1], spots[:, 0]), abs=1e-6)
    assert Lens(CAMERA).bearings(np.array([[220.0, 200.0]]))[0] == pytest.approx(math.atan(0.2))  # left is positive
    assert (Lens(dataclasses.replace(CAMERA, tilted_down_deg=10)).turn @ [0, 0, 1])[2] == pytest.approx(
        -math.sin(math.radians(10))
    )


def test_features_keep_their_numbers_while_the_picture_moves():
    rng = np.random.default_rng(1)
    scene = cv2.GaussianBlur(
        cv2.resize(rng.integers(0, 256, (60, 100), np.uint8), (1000, 600), interpolation=cv2.INTER_NEAREST), (0, 0), 1
    )
    d, first, last = CameraDecoder(CAMERA), {}, {}
    for i in range(8):
        move = np.array([[1, 0, -60 - 6.3 * i], [0, 1, -50 + 1.7 * i]])
        jpeg = cv2.imencode(".jpg", cv2.warpAffine(scene, move, (640, 400)), [cv2.IMWRITE_JPEG_QUALITY, 95])[
            1
        ].tobytes()
        (v,) = d.feed(Chunk(i, jpeg, i))
        assert len(set(v.ids)) == len(v.ids) == len(v.bearings) >= 50
        for n, spot in zip(v.ids, d._spots.copy(), strict=True):
            first.setdefault(n, (i, spot))
            last[n] = i, spot
    moved = [
        (b[1] - a[1]) / (b[0] - a[0])
        for a, b in zip(first.values(), (last[n] for n in first), strict=True)
        if b[0] - a[0] >= 4
    ]
    assert len(moved) > 30 and np.abs(np.array(moved) - [-6.3, 1.7]).max() < 0.1
    assert not list(d.feed(Chunk(9, b"not a picture", 9))) and d.unused == 1


def test_pictures_of_any_kind_become_gray():
    assert to_gray(np.full((4, 5, 3), 90, np.uint8)).shape == (4, 5)
    deep = to_gray((np.arange(20).reshape(4, 5) * 50).astype(np.uint16))
    assert deep.dtype == np.uint8 and deep.max() == 255


def test_the_lens_is_found_from_pictures_of_a_checkerboard(tmp_path):
    k, bend = np.array([[620.0, 0, 330], [0, 615, 190], [0, 0, 1]]), np.array([-0.15, 0.03, 0, 0, 0])
    rng, square = np.random.default_rng(3), 40
    board = np.kron(np.indices((9, 12)).sum(axis=0) % 2, np.ones((square, square))).astype(np.uint8) * 215 + 20
    board[:, :square] = board[:, -square:] = 235
    grid = np.stack(np.meshgrid(np.arange(640.0), np.arange(400.0)), axis=-1).reshape(-1, 1, 2)
    rays = np.column_stack([cv2.undistortPoints(grid, k, bend).reshape(-1, 2), np.ones(len(grid))])
    for i in range(14):
        turn, _ = cv2.Rodrigues(rng.uniform(-0.45, 0.45, 3))
        middle = np.array([rng.uniform(-2, 2), rng.uniform(-0.8, 0.8), rng.uniform(17, 21)])
        plane = np.column_stack([turn[:, 0], turn[:, 1], middle])  # where each ray meets the board
        at = rays @ np.linalg.inv(plane).T
        at = (at[:, :2] / at[:, 2:] + [6, 4.5]) * square - 0.5
        image = cv2.remap(board, at.reshape(400, 640, 2).astype(np.float32), None, cv2.INTER_LINEAR, borderValue=235)
        cv2.imwrite(str(tmp_path / f"{i:02}.png"), cv2.GaussianBlur(image, (0, 0), 0.7))
    got, miss, used = calibrate_lens(sorted(tmp_path.glob("*.png")), (9, 8))
    assert used >= 10 and miss < 0.3 and got.size == [640, 400]
    assert got.focal == pytest.approx([620, 615], rel=0.01) and got.center == pytest.approx([330, 190], abs=5)


# ---------- timing board ----------
def pulse_program():
    """The board's program and its pulse code, recorded instead of run on a chip."""
    code, labels, wrap = [], {}, {}

    class Step(list):
        def __getitem__(self, i):
            if isinstance(i, int) and self is code[-1] and i > 5:  # the [delay] after an instruction
                self.append(("delay", i))
                return self
            return super().__getitem__(i)

    def op(name):
        def add(*a):
            code.append(Step([name, *a]))
            return code[-1]

        return add

    names = {n: op(n) for n in ("pull", "mov", "wait", "set", "irq", "jmp")}
    names |= {n: n for n in ("isr", "osr", "x", "y", "pins", "pin", "y_dec", "x_dec")}
    names |= {"rel": lambda n: n, "label": lambda n: labels.__setitem__(n, len(code))}
    names |= {
        "wrap_target": lambda: wrap.__setitem__("to", len(code)),
        "wrap": lambda: wrap.__setitem__("at", len(code)),
    }

    def asm_pio(**_):
        def run(f):
            f.__globals__.update(names)
            f()
            for n in names:
                del f.__globals__[n]
            return code, labels, wrap

        return run

    rp2 = types.ModuleType("rp2")
    rp2.asm_pio, rp2.PIO = asm_pio, types.SimpleNamespace(OUT_LOW=0)
    machine = types.ModuleType("machine")
    machine.Pin = machine.Timer = object
    space = {"__name__": "board"}
    clock = types.ModuleType("time")
    clock.ticks_us, clock.ticks_diff = (lambda: space["now"] % 2**30), (lambda a, b: (a - b + 2**29) % 2**30 - 2**29)
    space["now"] = 0
    old = {n: sys.modules.get(n) for n in ("rp2", "machine", "time")}
    sys.modules |= {"rp2": rp2, "machine": machine, "time": clock}
    try:
        exec((ROOT / "rig_fusion/firmware/timing_board/main.py").read_text(), space)
    finally:
        for n, m in old.items():
            sys.modules.pop(n) if m is None else sys.modules.__setitem__(n, m)
    return space


def test_the_timing_board_gives_ten_even_pulses_after_every_gps_second():
    board = pulse_program()
    code, labels, wrap = board["pulses"]
    assert len(code) <= 32 and board["CLOCK"] == 10_000_000
    begins = [2_000_000, 12_000_300]  # steps at which the GPS pulse rises; it lasts 100 ms

    def level(at):
        return any(b <= at < b + 1_000_000 for b in begins)

    words, reg, at, now = [board["HOLD"], board["GAP"]], {}, 0, 0
    pins, edges, reports = 0, [], []
    while now < 23_000_000:
        parts = list(code[at])
        delay = sum(x[1] for x in parts if isinstance(x, tuple))
        name, *a = (x for x in parts if not isinstance(x, tuple))
        jump = None
        if name == "pull":
            reg["osr"] = words.pop(0)
        elif name == "mov":
            reg[a[0]] = reg[a[1]]
        elif name == "set" and a[0] == "pins":
            edges.append((now, pins, a[1]))
            pins = a[1]
        elif name == "set":
            reg[a[0]] = a[1]
        elif name == "irq":
            reports.append(now)
        elif name == "wait" and level(now) != a[0]:
            jump = at
        elif name == "jmp" and len(a) == 1:
            jump = labels[a[0]]
        elif name == "jmp":  # x_dec or y_dec: jump unless the counter is zero, and count down
            counter = a[0][0]
            if labels[a[1]] == at:  # a waiting loop: do all of its rounds but the last at once
                now, reg[counter] = now + reg[counter], 0
            jump = labels[a[1]] if reg[counter] else None
            reg[counter] -= 1
        now += 1 + delay
        at = jump if jump is not None else wrap["to"] if at + 1 == wrap["at"] else at + 1
    radar_on = [t for t, a, b in edges if b & 1 and not a & 1]
    radar_off = [t for t, a, b in edges if a & 1 and not b & 1]
    camera_on = [t for t, a, b in edges if b & 2 and not a & 2]
    camera_off = [t for t, a, b in edges if a & 2 and not b & 2]
    assert len(radar_on) == 20 == len(reports) and camera_on == radar_on
    for i, begin in enumerate(begins):
        first = radar_on[10 * i]
        assert 0 <= first - begin <= 5  # half a microsecond
        assert np.diff(radar_on[10 * i : 10 * i + 10]).tolist() == [1_000_000] * 9
    assert {b - a for a, b in zip(radar_on, radar_off, strict=True)} == {10}  # 1 us, between 25 ns and 4 us
    assert {b - a for a, b in zip(camera_on, camera_off, strict=True)} == {10_000 + 14}  # 1 ms


def test_the_timing_board_counts_on_when_its_counter_starts_again(capsys):
    board = pulse_program()
    report, d = board["Reporter"](), ClockDecoder()
    for t in range(0, 4000, 60):  # over an hour; the counter wraps every 18 minutes
        board["now"] = t * 1_000_000 + 17
        report.second(None)
        report.trigger(None)
        report.send()
    got = list(d.feed(Chunk(0, capsys.readouterr().out.encode())))
    assert [k.board for k in got if k.second] == pytest.approx([t + 17e-6 for t in range(0, 4000, 60)]) and d.bad == 0


# ---------- a serial port ----------
def test_watch_reads_a_real_serial_port(tmp_path):
    pytest.importorskip("serial")
    ours, theirs = os.openpty()
    (tmp_path / "s.toml").write_text(f'[clock]\nport = "{os.ttyname(theirs)}"\n')
    p = subprocess.Popen(
        [sys.executable, "-m", "rig_sensors", "watch", "clock", "-c", tmp_path / "s.toml"],
        env=ENV,
        stdout=subprocess.PIPE,
        text=True,
    )
    try:
        end, stop = time.monotonic() + 20, threading.Event()

        def talk():
            while time.monotonic() < end and not stop.wait(0.1):
                os.write(ours, b"S,3,4000000\r\nT,30,4000001\r\n")

        threading.Thread(target=talk, daemon=True).start()
        lines = [p.stdout.readline() for _ in range(2)]
        stop.set()
        assert "GPS second" in lines[0] and "4.000001" in lines[1]
        p.terminate()
        assert p.wait(5) == 0
    finally:
        p.kill()
        os.close(ours)
        os.close(theirs)
