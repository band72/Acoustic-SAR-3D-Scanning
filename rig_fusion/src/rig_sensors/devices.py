"""The connections to the real sensors. Each gives the same chunks of raw bytes that a recording holds."""

from __future__ import annotations

import logging
import select
import socket
import struct
import threading
import time
from collections.abc import Iterator
from typing import Any

from . import imu
from .radar import Profile
from .raw import Chunk
from .settings import Camera, Imu, Radar, Settings

log = logging.getLogger(__name__)


class SensorError(RuntimeError):
    """A sensor cannot be reached or does not answer as it should."""


def _missing(package: str) -> SensorError:
    return SensorError(f"The Python package {package} is missing. Install with: pip install '.[sensors]'")


def serial_chunks(port: str, baud: int, stop: threading.Event) -> Iterator[Chunk]:
    """The timing board and the RTK receiver."""
    try:
        import serial
    except ImportError as e:
        raise _missing("pyserial") from e
    try:
        with serial.Serial(port, baud, timeout=0.2, exclusive=True) as s:
            s.reset_input_buffer()
            while not stop.is_set():
                data = s.read(1)
                t = time.monotonic()
                if data:
                    yield Chunk(t, data + s.read(s.in_waiting))
    except serial.SerialException as e:
        raise SensorError(str(e)) from e


def imu_chunks(cfg: Imu, stop: threading.Event) -> Iterator[Chunk]:
    try:
        import spidev
    except ImportError as e:
        raise _missing("spidev") from e
    spi = spidev.SpiDev()
    try:
        spi.open(cfg.bus, cfg.chip)
        spi.max_speed_hz, spi.mode = 1_000_000, 0
        yield from read_imu(spi, cfg.rate_hz, stop)
    except OSError as e:
        raise SensorError(f"/dev/spidev{cfg.bus}.{cfg.chip}: {e}") from e
    finally:
        spi.close()


def read_imu(spi: Any, rate: int, stop: threading.Event) -> Iterator[Chunk]:
    spi.xfer2(list(imu.RESET))
    time.sleep(0.005)
    if (who := spi.xfer2([imu.WHO | 0x80, 0])[1]) != imu.IDENTITY:
        raise SensorError(f"The IMU answers {who:#04x} instead of {imu.IDENTITY:#04x}. Check the wiring and the chip")
    for register, value in imu.SETUP:
        spi.xfer2([register, value])
        time.sleep(0.001)
    if any(spi.xfer2([register | 0x80, 0])[1] != value for register, value in imu.SETUP):
        raise SensorError("The IMU did not keep its settings")
    time.sleep(0.1)  # the gyroscope needs 45 ms to start
    due = time.monotonic()
    while not stop.is_set():
        data = spi.xfer2([imu.FIRST | 0x80] + [0] * imu.READING.size)
        now = time.monotonic()
        yield Chunk(now, bytes(data[1:]))
        due = max(due + 1 / rate, now - 1 / rate)  # after a delay, do not hurry to catch up
        time.sleep(max(0.0, due - time.monotonic()))


# ---------- radar ----------
COMMAND_PORT, DATA_PORT = 4096, 4098
RECORD_START, RECORD_STOP, CONFIG_FPGA, CONNECT, CONFIG_PACKETS = 0x05, 0x06, 0x03, 0x09, 0x0B
PACKET = 1456  # bytes of samples in one packet, after a 4-byte number and a 6-byte position
QUIET = 0.015  # s without packets: the scan is over


class CaptureCard:
    """Commands to the DCA1000EVM: TI SPRUIJ4A, tables 12 to 14."""

    def __init__(self, cfg: Radar, port: int = COMMAND_PORT) -> None:
        self._to = (cfg.card_ip, port)
        self._delay = cfg.packet_delay_us
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind((cfg.computer_ip, port))
        except OSError as e:
            self._socket.close()
            raise SensorError(f"This computer does not have the address {cfg.computer_ip}, or it is in use: {e}") from e
        self._socket.settimeout(1)

    def send(self, code: int, body: bytes = b"") -> None:
        self._socket.sendto(struct.pack("<HHH", 0xA55A, code, len(body)) + body + struct.pack("<H", 0xEEAA), self._to)
        end = time.monotonic() + 2
        while time.monotonic() < end:
            try:
                got = self._socket.recv(2048)
            except TimeoutError:
                break
            if len(got) >= 8 and struct.unpack_from("<HH", got) == (0xA55A, code):
                if status := struct.unpack_from("<H", got, 4)[0]:
                    raise SensorError(f"The capture card refused command {code:#04x} (status {status})")
                return
        raise SensorError(f"The capture card at {self._to[0]} does not answer. Check its power, cable and address")

    def setup(self) -> None:
        self.send(CONNECT)
        # Raw data, four lanes, from the radar, to Ethernet, 16 bits, timer 30
        self.send(CONFIG_FPGA, bytes([1, 1, 1, 2, 3, 30]))
        self.send(CONFIG_PACKETS, struct.pack("<HHH", PACKET + 16, self._delay * 125, 0))  # the delay in steps of 8 ns

    def close(self) -> None:
        self._socket.close()


class ScanBuilder:
    """Puts packets together to scans. Each packet says where its bytes belong, so order and gaps do not matter."""

    def __init__(self, size: int) -> None:
        self.size = size
        self._scan = -1
        self._data = bytearray(size)
        self._have = 0
        self._t = 0.0
        self._done = -1
        self.end = 0  # up to where bytes have come

    def add(self, t: float, packet: bytes | memoryview) -> Iterator[Chunk]:
        position, data = int.from_bytes(packet[4:10], "little"), packet[10:]
        self.end = max(self.end, position + len(data))
        while len(data):
            scan, at = divmod(position, self.size)
            part = data[: self.size - at]
            if scan > self._scan:
                yield from self.finish()
                self._scan, self._have, self._t = scan, 0, t
                self._data = bytearray(self.size)
            if scan == self._scan and scan != self._done:
                self._data[at : at + len(part)] = part
                self._have += len(part)
                if self._have >= self.size:
                    yield from self.finish()
            position, data = position + len(part), data[len(part) :]

    def finish(self) -> Iterator[Chunk]:
        """Pass on the scan at hand. The card keeps back its last few bytes until the next scan: they are not lost."""
        if self._scan > self._done:
            missing = self.size - self._have
            lost = 0.0 if missing < PACKET else missing / self.size
            self._done = self._scan
            yield Chunk(self._t, bytes(self._data), self._scan, lost)

    @property
    def shifted(self) -> bool:
        """At a pause between two scans: did the bytes end in the middle of one? The card may keep back a few."""
        return -self.end % self.size >= PACKET


def radar_chunks(
    cfg: Radar, stop: threading.Event, ports: tuple[int, int] = (COMMAND_PORT, DATA_PORT)
) -> Iterator[Chunk]:
    size = Profile.of(cfg).frame_bytes
    card = CaptureCard(cfg, ports[0])
    data = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        data.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 << 20)
        if (room := data.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) // 2) < 2 * size:
            log.warning(
                "Radar: Linux gives the network buffer only %d kB, so packets may be lost. "
                "Raise it with: sudo sysctl -w net.core.rmem_max=33554432",
                room // 1024,
            )
        data.bind((cfg.computer_ip, ports[1]))
        card.setup()
        try:
            yield from _scans(card, data, size, stop)
        finally:
            card.send(RECORD_STOP)
    finally:
        data.close()
        card.close()


def _scans(card: CaptureCard, data: socket.socket, size: int, stop: threading.Event) -> Iterator[Chunk]:
    """Start recording between two scans. The radar may be running already, and a start in mid-scan shifts all bytes.

    Every pause shows whether the bytes still end where a scan does. Nothing is passed on before the first such pause.
    """
    poll, buffer = select.poll(), bytearray(2048)
    poll.register(data, select.POLLIN)
    data.setblocking(False)
    view, tries = memoryview(buffer), 0
    while not stop.is_set():
        if tries == 10:
            raise SensorError("The radar's scans do not have the size in the settings. Load the profile that matches")
        tries += 1
        card.send(RECORD_START)
        build, sure, held, wrong, seen = ScanBuilder(size), False, list[Chunk](), 0, 0
        while not stop.is_set():
            got: list[Chunk] = []
            if poll.poll(QUIET * 1000):
                t = time.monotonic()
                while True:
                    try:
                        n = data.recv_into(buffer)
                    except BlockingIOError:
                        break
                    if n > 10:
                        got += build.add(t, view[:n])
            else:
                if build.end > seen:  # a pause after new data
                    seen = build.end
                    wrong = wrong + 1 if build.shifted else 0
                    if wrong and (not sure or wrong == 3):  # later on, once or twice may be lost packets
                        break
                    if not wrong:
                        sure, tries = True, 0
                    got += build.finish()
                if sure:
                    yield from held + got
                    held = []
                poll.poll(200)
                continue
            if sure:
                yield from got
            else:
                held += got
                if len(held) >= 5:
                    log.warning("Radar: there is no pause between scans, so a start in mid-scan would not be noticed")
                    sure = True
                    yield from held
                    held = []
        if not stop.is_set():
            card.send(RECORD_STOP)
            while poll.poll(5):  # throw away what is still on its way
                data.recv(2048)


# ---------- camera ----------
def camera_chunks(cfg: Camera, stop: threading.Event) -> Iterator[Chunk]:
    from .camera import cv2, to_gray

    v = cv2.VideoCapture(cfg.device, cv2.CAP_V4L2)
    try:
        if not v.isOpened():
            raise SensorError(f"Cannot open the camera {cfg.device}")
        if cfg.fourcc:
            v.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter.fourcc(*cfg.fourcc.ljust(4)[:4]))
        v.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.size[0])
        v.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.size[1])
        v.set(cv2.CAP_PROP_BUFFERSIZE, 4)
        count, warned = 0, False
        while not stop.is_set():
            if not v.grab():
                raise SensorError(f"The camera {cfg.device} stopped giving pictures")
            now, t = time.monotonic(), v.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not 0 <= now - t < 2:  # this driver uses another clock
                if not warned:
                    log.warning("Camera: the driver gives no usable time stamps; the arrival times are used instead")
                t, warned = now, True
            ok, picture = v.retrieve()
            if not ok:
                continue
            gray = to_gray(picture)
            if gray.shape != (cfg.size[1], cfg.size[0]):
                raise SensorError(f"The camera gives {gray.shape[1]} x {gray.shape[0]} pixels, not {cfg.size}")
            done, jpeg = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if done:
                yield Chunk(t, jpeg.tobytes(), count)
            count += 1
    finally:
        v.release()


def open_device(sensor: str, s: Settings, stop: threading.Event) -> Iterator[Chunk]:
    if sensor == "clock":
        return serial_chunks(s.clock.port, 115200, stop)
    if sensor == "rtk":
        return serial_chunks(s.rtk.port, s.rtk.baud, stop)
    if sensor == "imu":
        return imu_chunks(s.imu, stop)
    if sensor == "radar":
        return radar_chunks(s.radar, stop)
    return camera_chunks(s.camera, stop)
