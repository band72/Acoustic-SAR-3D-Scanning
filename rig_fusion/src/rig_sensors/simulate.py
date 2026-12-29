"""A made-up drive in the sensors' own raw formats, to try the programs and test them without any hardware.

The echoes are worked out from the true distance between every antenna and every object at the time of every chirp.
Nothing here uses the decoders' formulas, so an error in one of them shows up as a wrong path.
"""

from __future__ import annotations

import binascii
import dataclasses
import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from rig_fusion.geometry import Array
from rig_fusion.stream import write_file

from . import imu, rtk
from .camera import Lens, cv2
from .radar import RX, TX, C, Profile
from .raw import Chunk, RawWriter
from .record import COPY, MARK
from .settings import Radar, Settings

RADAR_AHEAD, CAMERA_AHEAD, CAMERA_UP, RADAR_UP = 2.5, 1.5, 1.4, 0.6  # m; the first two as in rig-fusion's settings
ORIGIN = (48.0, 11.0, 500.0)  # an arbitrary spot
GPS_START = 2400 * rtk.WEEK + 100_000  # pulse 0 is this GPS second
GYRO_ERROR = 0.3  # deg/s


class World:
    """A street with posts, signs and house corners, a bend, and one car coming the other way."""

    def __init__(self, seconds: float, seed: int) -> None:
        self.rng = rng = np.random.default_rng(seed)
        self.t = np.arange(-1, seconds + 2, 1e-3)
        speed = 8 * np.clip((self.t + 1) / 4, 0.1, 1)
        bend = np.clip((self.t - seconds * 0.35) / 1, 0, 1) * np.clip((seconds * 0.75 - self.t) / 1, 0, 1)
        self.rate = 0.3 * bend  # rad/s
        self.speed = speed
        heading = 0.4 + np.cumsum(self.rate) * 1e-3
        self.path = np.column_stack(
            [np.cumsum(speed * np.cos(heading)) * 1e-3, np.cumsum(speed * np.sin(heading)) * 1e-3, heading]
        )
        self.path[:, :2] -= self.path[1000, :2]
        along = np.arange(0, len(self.t), 240)
        spots = []
        for i in along:
            x, y, h = self.path[i]
            for side in (-1, 1):
                off, ahead = side * rng.uniform(4.5, 13), rng.uniform(0, 45) * (i == along[-1])
                spots.append([x + ahead * math.cos(h) - off * math.sin(h), y + ahead * math.sin(h) + off * math.cos(h)])
        end = self.path[-1]  # what stands beyond the end of the drive
        for _ in range(40):
            a, b = rng.uniform(5, 60), rng.uniform(-14, 14)
            spots.append(
                [
                    end[0] + a * math.cos(end[2]) - b * math.sin(end[2]),
                    end[1] + a * math.sin(end[2]) + b * math.cos(end[2]),
                ]
            )
        xy = np.array(spots)
        near = np.min(np.hypot(xy[:, None, 0] - self.path[::50, 0], xy[:, None, 1] - self.path[::50, 1]), axis=1)
        xy = xy[near > 3.5]  # nothing stands on the road
        self.spots = np.column_stack([xy, rng.uniform(0.3, 1.2, len(xy))])
        self.strength = rng.uniform(0.6, 1.6, len(xy))
        self.signs = [
            cv2.resize(rng.integers(20, 236, (5, 5), np.uint8), (64, 64), interpolation=cv2.INTER_NEAREST) for _ in xy
        ]
        self.sign_up = rng.uniform(0.8, 3.0, len(xy))

    def pose(self, t: Array | float) -> Array:
        return np.column_stack([np.interp(t, self.t, self.path[:, k]) for k in range(3)])

    def other_car(self, t: Array) -> Array:
        """Three points of a car that passes on the left at 6 m/s."""
        x, y, h = self.path[1000]
        ahead = 60 - 6 * np.asarray(t)[:, None] + np.array([0.0, 0.8, 2.0])
        left = np.array([2.6, 3.4, 2.6])
        return np.stack([x + ahead * np.cos(h) - left * np.sin(h), y + ahead * np.sin(h) + left * np.cos(h)], axis=-1)


def radar_scan(w: World, cfg: Radar, p: Profile, t: float, rng: np.random.Generator) -> bytes:
    """One scan as the capture card would send it."""
    chirps = t + np.arange(p.loops * TX) * p.chirp
    pose = w.pose(chirps)
    cos, sin = np.cos(pose[:, 2]), np.sin(pose[:, 2])
    middle = pose[len(pose) // 2]
    ahead = (w.spots[:, 0] - middle[0]) * math.cos(middle[2]) + (w.spots[:, 1] - middle[1]) * math.sin(middle[2])
    use = (ahead > RADAR_AHEAD + 0.5) & (ahead < p.farthest)
    fixed = np.broadcast_to(w.spots[use][:, :2], (len(chirps), int(use.sum()), 2))
    spots = np.concatenate([fixed, w.other_car(chirps)], axis=1)  # (chirp, object, x and y)
    up = np.concatenate([w.spots[use][:, 2], np.full(3, 0.5)]) - RADAR_UP
    size = np.concatenate([w.strength[use], np.full(3, 1.5)])
    dx, dy = spots[..., 0] - pose[:, None, 0], spots[..., 1] - pose[:, None, 1]
    x = cos[:, None] * dx + sin[:, None] * dy - RADAR_AHEAD  # seen from the radar: ahead and left
    y = -sin[:, None] * dx + cos[:, None] * dy
    left = math.radians(cfg.turned_left_deg)
    x, y = x * math.cos(left) + y * math.sin(left), y * math.cos(left) - x * math.sin(left)
    half = p.wave / 2 * (-1 if cfg.mirrored else 1)
    sender = np.tile([0.0, -4 * half], p.loops)[:, None]  # TX3 sits two wavelengths to the right of TX1
    out = np.sqrt(x**2 + (y - sender) ** 2 + up**2)
    back = np.sqrt(x[None] ** 2 + (y[None] + np.arange(RX)[:, None, None] * half) ** 2 + up**2)
    delay = (out[None] + back + 2 * cfg.range_offset_cm / 100) / C  # (receiver, chirp, object)
    level = 9000 * size * np.clip(np.cos(np.arctan2(y, x)), 0, 1) ** 2 / out**2
    level = np.where(x > 0.5, np.minimum(level, 1500), 0)
    tones = delay[0] * p.slope / p.rate  # turns per sample
    samples = np.exp(2j * np.pi * tones[:, :, None] * np.arange(p.samples)).astype(np.complex64)
    middle_hz = C / p.wave - p.slope * p.samples / 2 / p.rate
    start = (level * np.exp(2j * np.pi * ((middle_hz * delay) % 1))).astype(np.complex64)
    echo = np.einsum("rco,cos->csr", start, samples, optimize=True)
    parts = [echo.imag, echo.real] if cfg.iq_swapped else [echo.real, echo.imag]
    data = np.stack(parts, axis=2) + rng.normal(0, 12, (len(chirps), p.samples, 2, RX))
    return np.clip(np.rint(data), -32768, 32767).astype("<i2").tobytes()


def picture(w: World, s: Settings, lens: Lens, t: float, rng: np.random.Generator) -> bytes:
    width, height = s.camera.size
    x, y, h = w.pose(t)[0]
    d = w.spots[:, :2] - [x, y]
    seen = np.column_stack(
        [
            math.cos(h) * d[:, 0] + math.sin(h) * d[:, 1] - CAMERA_AHEAD,
            -math.sin(h) * d[:, 0] + math.cos(h) * d[:, 1],
            w.sign_up - CAMERA_UP,
        ]
    )
    eye = seen @ lens.turn  # right, down, ahead
    image = np.full((height, width), 128, np.uint8)
    for i in np.argsort(-eye[:, 2]):
        if not 2 < eye[i, 2] < 60:
            continue
        k = np.array(
            [[s.camera.focal[0], 0, s.camera.center[0]], [0, s.camera.focal[1], s.camera.center[1]], [0, 0, 1]]
        )
        at, _ = cv2.projectPoints(eye[i][None, None], np.zeros(3), np.zeros(3), k, np.array(s.camera.distortion))
        u, v = at.ravel()
        size = s.camera.focal[0] * 1.2 / eye[i, 2]
        left, top, n = math.floor(u - size / 2), math.floor(v - size / 2), math.ceil(size) + 1
        x0, y0, x1, y1 = max(0, left), max(0, top), min(width, left + n), min(height, top + n)
        if x1 - x0 < 4 or y1 - y0 < 4:
            continue
        scale = size / 64
        # A pixel's middle has a whole number, so the sign's own middle lies at 31.5
        move = np.array([[scale, 0, u - 31.5 * scale - x0], [0, scale, v - 31.5 * scale - y0]])
        spot = image[y0:y1, x0:x1]
        soft = cv2.GaussianBlur(w.signs[i], (0, 0), max(0.3, 0.4 / scale)) if scale < 1 else w.signs[i]
        cv2.warpAffine(
            soft, move, (x1 - x0, y1 - y0), dst=spot, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT
        )
    noisy = np.clip(image + rng.normal(0, 2, image.shape), 0, 255).astype(np.uint8)
    return bytes(cv2.imencode(".jpg", noisy, [cv2.IMWRITE_JPEG_QUALITY, 95])[1])


def block(number: int, gps: float, body: bytes) -> bytes:
    body += bytes(-(rtk.HEADER.size + len(body)) % 4)
    week, tow = divmod(round(gps * 1000), rtk.WEEK * 1000)
    rest = rtk.HEADER.pack(b"$@", 0, number, rtk.HEADER.size + len(body), tow, week)[4:] + body
    return b"$@" + binascii.crc_hqx(rest, 0).to_bytes(2, "little") + rest


def fix(w: World, s: Settings, t: float, gps: float, rng: np.random.Generator, kind: int = 4) -> bytes:
    x, y, h = w.pose(t)[0]
    ahead, left = s.rtk.antenna_ahead_cm / 100, s.rtk.antenna_left_cm / 100
    noise = rng.normal(0, 0.01 if kind == 4 else 0.4, 2)
    east = x + ahead * math.cos(h) - left * math.sin(h) + noise[0]
    north = y + ahead * math.sin(h) + left * math.cos(h) + noise[1]
    lat0, lon0 = math.radians(ORIGIN[0]), math.radians(ORIGIN[1])
    e2, a = 6.69437999014e-3, 6378137.0
    m = a * (1 - e2) / (1 - e2 * math.sin(lat0) ** 2) ** 1.5 + ORIGIN[2]  # radii of curvature: good to 0.01 mm here
    n = a / math.sqrt(1 - e2 * math.sin(lat0) ** 2) + ORIGIN[2]
    lat = lat0 + north / m - math.tan(lat0) * east**2 / (2 * m * n)
    lon = lon0 + east / (n * math.cos(lat0)) + math.tan(lat0) * east * north / (n * m * math.cos(lat0))
    heading = (90 - math.degrees(h) + s.rtk.heading_offset_deg + rng.normal(0, 0.15)) % 360
    drop = (east**2 + north**2) / 2 / a  # a level road follows the plane at the origin, not the round earth
    pvt = rtk.PVT_BODY.pack(kind, 0, lat, lon, ORIGIN[2] + drop) + bytes(62)
    attitude = rtk.ATTITUDE_BODY.pack(20, 0, 2, 0, heading, 0.0, 0.0) + bytes(12)
    return block(rtk.PVT | 2 << 13, gps, pvt) + block(rtk.ATTITUDE, gps, attitude)


@dataclasses.dataclass
class Faults:
    """Things that go wrong on real drives."""

    missed_trigger: int | None = None  # the radar does not see this pulse
    float_from: float = math.inf  # RTK is only "float" from here ...
    float_to: float = math.inf  # ... to here
    lost_pictures: tuple[int, ...] = ()


def simulate(folder: Path, s: Settings, seconds: float = 20, seed: int = 1, faults: Faults | None = None) -> None:
    """Write a raw recording, and the true path as truth.csv."""
    faults = faults or Faults()
    w, p, dt = World(seconds, seed), Profile.of(s.radar), s.dt
    folder.mkdir(parents=True, exist_ok=False)
    s = dataclasses.replace(s, rtk=dataclasses.replace(s.rtk, origin=list(ORIGIN)))
    write_file(folder / COPY, s.to_toml())
    (folder / MARK).touch()
    pulses, rng = round(seconds / dt), np.random.default_rng(seed + 1)
    host0, board0 = 5000.0, 37.123456  # pulse 0 on this computer's clock and on the timing board's
    drift = 1 + 20e-6  # the board's crystal

    clock = RawWriter(folder, "clock")
    for n in range(pulses):
        kinds = ("S", "T") if n % s.clock.rate_hz == 0 else ("T",)
        for kind in kinds:
            number = n // s.clock.rate_hz if kind == "S" else n
            line = f"{kind},{number},{round((board0 + n * dt * drift) * 1e6)}\r\n"
            clock.add(Chunk(host0 + n * dt + 0.0004 + rng.exponential(0.0005), line.encode()))
    clock.close()

    receiver, every = RawWriter(folder, "rtk"), 0.05
    for n in range(round(seconds / every)):
        t = n * every
        mode = 5 if faults.float_from <= t < faults.float_to else 4
        data, late = fix(w, s, t, GPS_START + t, rng, mode), 0.045 + rng.exponential(0.004)
        cut = int(rng.integers(1, len(data)))  # a serial port cuts blocks anywhere
        receiver.add(Chunk(host0 + t + late, b"$PASHR,noise\r\n" + data[:cut] if n % 7 == 0 else data[:cut]))
        receiver.add(Chunk(host0 + t + late + 0.001, data[cut:]))
    receiver.close()

    chip = RawWriter(folder, "imu")
    size, up = math.hypot(*s.imu.up), np.array(s.imu.up)
    for t in np.arange(-0.3, seconds, 1 / s.imu.rate_hz):
        turn = math.degrees(np.interp(t, w.t, w.rate)) + GYRO_ERROR
        gyro = np.rint((turn * up / size + rng.normal(0, 0.05, 3)) * imu.PER_DEG_S).astype(int)
        accel = np.rint((up / size + rng.normal(0, 0.01, 3)) * imu.PER_G).astype(int)
        chip.add(Chunk(host0 + t + 0.0005, imu.READING.pack(100, *accel.tolist(), *gyro.tolist())))
    chip.close()

    lens = Lens(s.camera)
    seeds = np.random.SeedSequence(seed + 2).spawn(2 * pulses)
    scans, pictures = RawWriter(folder, "radar"), RawWriter(folder, "camera")

    def scan(n: int) -> tuple[bytes, bytes]:
        one, two = np.random.default_rng(seeds[2 * n]), np.random.default_rng(seeds[2 * n + 1])
        radar = radar_scan(w, s.radar, p, n * dt, one) if s.radar.enabled else b""
        return radar, picture(w, s, lens, n * dt, two) if s.camera.enabled else b""

    count = taken = 0
    with ThreadPoolExecutor(4) as pool:
        for first in range(0, pulses, 16):
            for n, (radar, image) in enumerate(pool.map(scan, range(first, min(first + 16, pulses))), first):
                if radar and n != faults.missed_trigger:
                    scans.add(Chunk(host0 + n * dt + 0.0015 + rng.exponential(0.001), radar, count))
                    count += 1
                if image and n not in faults.lost_pictures:
                    pictures.add(Chunk(host0 + n * dt + 0.012 + rng.exponential(0.001), image, taken))
                    taken += 1
    scans.close()
    pictures.close()
    times = np.arange(pulses) * dt
    path = np.column_stack([times, w.pose(times)]) * [1, 100, 100, 180 / math.pi]
    rows = [f"{a:.6f},{x:.4f},{y:.4f},{h:.6f}" for a, x, y, h in path.tolist()]
    write_file(folder / "truth.csv", "t_s,x_cm,y_cm,heading_deg\n" + "\n".join(rows) + "\n")
