"""Reading lines from files and pipes, and writing files safely."""

from __future__ import annotations

import errno
import gzip
import os
import select
import stat
import tempfile
import threading
import zlib
from collections.abc import Iterator
from pathlib import Path
from typing import IO

from .frames import MAX_LINE, LogError


def read_lines(path: Path) -> Iterator[str]:
    """The lines of a log file, which may be compressed with gzip."""
    opener = gzip.open if path.suffix == ".gz" else open
    try:
        with opener(path, "rt", encoding="utf-8", errors="replace") as f:
            while line := f.readline(MAX_LINE + 1):
                if len(line) > MAX_LINE:
                    raise LogError("A line is too long")
                if line.strip():
                    yield line
    except (EOFError, zlib.error, gzip.BadGzipFile) as e:
        raise LogError("The compressed file is damaged") from e


def follow(fd: int, stop: threading.Event) -> Iterator[str]:
    """Lines from a pipe as they arrive, until the writer closes it or stop is set.

    It never waits longer than a fifth of a second, so the program can always be stopped.
    """
    poll, rest = select.poll(), b""
    poll.register(fd, select.POLLIN | select.POLLHUP)
    while not stop.is_set():
        if not poll.poll(200):
            continue
        try:
            block = os.read(fd, 1 << 20)
        except BlockingIOError:
            continue
        if not block:
            break
        *lines, rest = (rest + block).split(b"\n")
        if len(rest) > MAX_LINE:
            raise LogError("A line is too long")
        for line in lines:
            if line.strip():
                yield line.decode("utf-8", "replace")
            if stop.is_set():
                return
    if rest.strip() and not stop.is_set():
        yield rest.decode("utf-8", "replace")


def open_pipe(path: Path) -> int:
    """Open a named pipe without waiting for a writer."""
    if not stat.S_ISFIFO(path.stat().st_mode):
        raise OSError(errno.EINVAL, "Not a named pipe (make one with mkfifo)", str(path))
    return os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)


def write_file(path: Path, text: str, mode: int = 0o644) -> None:
    """Write a whole file or nothing: a power cut never leaves half of one."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
            os.fchmod(f.fileno(), mode)
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


class Recorder:
    """Keeps every line that came in, so a drive can be solved again later."""

    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._file: IO[str] = path.open("x", encoding="utf-8")

    def add(self, line: str) -> None:
        self._file.write(line.rstrip("\r\n") + "\n")

    def close(self) -> None:
        self._file.close()
