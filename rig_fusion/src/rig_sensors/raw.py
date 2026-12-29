"""Raw recordings. Each sensor has two files: its bytes, exactly as they came, and an index that says when.

A recording can be processed again later, with other settings or better code. Times are seconds on this
computer's steady clock (CLOCK_MONOTONIC), which Linux also uses to stamp camera pictures.
"""

from __future__ import annotations

import dataclasses
import errno
import shutil
from collections.abc import Iterator
from pathlib import Path

from rig_fusion.frames import LogError

FILES = {"clock": "clock.txt", "rtk": "rtk.sbf", "imu": "imu.bin", "radar": "radar.bin", "camera": "camera.mjpeg"}
TITLE = "t_s,count,lost,offset,bytes"
KEEP_FREE = 500_000_000  # bytes of the disk that raw data never uses


@dataclasses.dataclass(frozen=True, slots=True)
class Chunk:
    """Some bytes from a sensor. For radar and camera, one whole scan or picture."""

    t: float
    data: bytes
    count: int = 0  # number of the scan or picture, counted by the sensor
    lost: float = 0.0  # share of the scan that never arrived


class RawWriter:
    def __init__(self, folder: Path, sensor: str) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / FILES[sensor]
        self._data = path.open("xb")
        self._index = path.with_suffix(path.suffix + ".csv").open("x", encoding="utf-8")
        self._index.write(TITLE + "\n")
        self._folder = folder
        self._at = 0
        self._flushed = 0.0

    def add(self, c: Chunk) -> None:
        self._data.write(c.data)
        self._index.write(f"{c.t:.6f},{c.count},{c.lost:.4f},{self._at},{len(c.data)}\n")
        self._at += len(c.data)
        if c.t - self._flushed > 1:  # a power cut costs about one second
            self._data.flush()
            self._index.flush()
            self._flushed = c.t
            if shutil.disk_usage(self._folder).free < KEEP_FREE:
                raise OSError(errno.ENOSPC, "The disk is almost full")

    def close(self) -> None:
        self._data.close()
        self._index.close()


def read_raw(folder: Path, sensor: str) -> Iterator[Chunk]:
    path = folder / FILES[sensor]
    with path.open("rb") as data, path.with_suffix(path.suffix + ".csv").open(encoding="utf-8") as index:
        title = index.readline().strip()
        if title and title != TITLE:  # it may be empty after a power cut
            raise LogError(f"{path.name}.csv is not an index of raw data")
        for line in index:
            try:
                t, count, lost, offset, size = line.split(",")
                chunk = float(t), int(count), float(lost), int(offset), int(size)
            except ValueError:
                return  # the last line was cut off
            if data.tell() != chunk[3]:
                data.seek(chunk[3])
            block = data.read(chunk[4])
            if len(block) < chunk[4]:
                return
            yield Chunk(chunk[0], block, chunk[1], chunk[2])
