"""Camera: follows features from picture to picture and gives their directions, seen from the vehicle."""

from __future__ import annotations

import dataclasses
import logging
import math
from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

import cv2 as _cv2
import numpy as np
from numpy.typing import NDArray

from rig_fusion.frames import LogError
from rig_fusion.geometry import Array

from .raw import Chunk
from .settings import Camera

log = logging.getLogger(__name__)
cv2: Any = _cv2  # its type hints change from version to version
Picture = NDArray[np.uint8]
FLOW: dict[str, Any] = {"winSize": (21, 21), "maxLevel": 4, "criteria": (3, 30, 0.01)}
BACK = 0.6  # pixels: a feature followed there and back must return this close to where it began


@dataclasses.dataclass(frozen=True, slots=True)
class View:
    t: float
    count: int
    ids: list[int]
    bearings: Array  # rad, counterclockwise from straight ahead


def to_gray(picture: NDArray[Any]) -> Picture:
    """Any picture a camera may deliver, as 8-bit gray."""
    if picture.ndim == 3 and picture.shape[2] == 1:
        picture = picture[:, :, 0]
    if picture.dtype == np.uint16:  # 10 or 12 bits in 16: use the range that is there
        picture = cv2.normalize(picture, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
    return np.asarray(cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY) if picture.ndim == 3 else picture, np.uint8)


class Lens:
    """Turns pixels into directions."""

    def __init__(self, cfg: Camera) -> None:
        self._matrix = np.array([[cfg.focal[0], 0, cfg.center[0]], [0, cfg.focal[1], cfg.center[1]], [0, 0, 1]])
        self._distortion = np.array(cfg.distortion)
        # From the camera's axes (right, down, ahead) to the vehicle's (ahead, left, up)
        yaw, tilt, roll = (math.radians(a) for a in (cfg.turned_left_deg, cfg.tilted_down_deg, cfg.rolled_right_deg))
        cy, sy, ct, st, cr, sr = (
            math.cos(yaw),
            math.sin(yaw),
            math.cos(tilt),
            math.sin(tilt),
            math.cos(roll),
            math.sin(roll),
        )
        turn = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
        lean = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        self.turn = turn @ lean @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])

    def bearings(self, pixels: NDArray[np.float32]) -> Array:
        if not len(pixels):
            return np.zeros(0)
        flat = cv2.undistortPoints(pixels.reshape(-1, 1, 2).astype(np.float64), self._matrix, self._distortion)
        rays = np.column_stack([flat.reshape(-1, 2), np.ones(len(pixels))]) @ self.turn.T
        return np.asarray(np.arctan2(rays[:, 1], rays[:, 0]), float)


class CameraDecoder:
    def __init__(self, cfg: Camera) -> None:
        self.cfg, self.lens = cfg, Lens(cfg)
        self._last: Picture | None = None
        self._spots: NDArray[np.float32] = np.zeros((0, 2), np.float32)
        self._ids: list[int] = []
        self._next = 0
        self.unused = 0

    def feed(self, c: Chunk) -> Iterator[View]:
        picture = cv2.imdecode(np.frombuffer(c.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if picture is None:
            self.unused += 1
            return
        yield self.look(np.asarray(picture, np.uint8), c.t, c.count)

    def look(self, gray: Picture, t: float, count: int) -> View:
        if self._last is not None and self._last.shape != gray.shape:
            raise LogError("The camera's picture size changed")
        if self._last is not None and len(self._spots):
            self._follow(self._last, gray)
        if len(self._ids) < 0.75 * self.cfg.most_features:
            self._find(gray)
        self._last = gray
        return View(t, count, list(self._ids), self.lens.bearings(self._spots))

    def _follow(self, old: Picture, new: Picture) -> None:
        there, ok, _ = cv2.calcOpticalFlowPyrLK(old, new, self._spots[:, None], None, **FLOW)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(new, old, there, None, **FLOW)
        spots: NDArray[np.float32] = there.reshape(-1, 2)
        h, w = new.shape
        good = (ok.ravel() == 1) & (ok2.ravel() == 1)
        good &= np.hypot(*(back.reshape(-1, 2) - self._spots).T) < BACK
        good &= (spots[:, 0] > 4) & (spots[:, 0] < w - 5) & (spots[:, 1] > 4) & (spots[:, 1] < self._bottom(h) - 5)
        self._spots = spots[good]
        self._ids = [i for i, g in zip(self._ids, good, strict=True) if g]

    def _bottom(self, height: int) -> int:
        return round(height * (1 - self.cfg.ignore_bottom_percent / 100))

    def _find(self, gray: Picture) -> None:
        h, w = gray.shape
        apart = max(8, w // 45)
        free = np.zeros_like(gray)
        free[8 : self._bottom(h) - 8, 8:-8] = 255
        for x, y in self._spots:
            cv2.circle(free, (round(float(x)), round(float(y))), apart, 0, -1)
        found = cv2.goodFeaturesToTrack(gray, self.cfg.most_features - len(self._ids), 0.02, apart, mask=free)
        if found is None:
            return
        ends = (3, 20, 0.01)
        fine: NDArray[np.float32] = cv2.cornerSubPix(gray, np.asarray(found, np.float32), (4, 4), (-1, -1), ends)
        fine = fine.reshape(-1, 2)
        self._spots = np.vstack([self._spots, fine]).astype(np.float32)
        self._ids += range(self._next, self._next + len(fine))
        self._next += len(fine)


def calibrate_lens(pictures: Sequence[Path], corners: tuple[int, int]) -> tuple[Camera, float, int]:
    """Lens numbers from pictures of a checkerboard. Returns settings, the typical miss in pixels, pictures used."""
    board = np.zeros((corners[0] * corners[1], 3), np.float32)
    board[:, :2] = np.mgrid[0 : corners[0], 0 : corners[1]].T.reshape(-1, 2)
    seen, size = [], None
    for path in pictures:
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise LogError(f"{path} is not a picture")
        if size is not None and gray.shape != size:
            raise LogError(f"{path} has another size than the pictures before it")
        size = gray.shape
        found, at = cv2.findChessboardCornersSB(gray, corners)
        if found:
            seen.append(at)
        else:
            log.warning("%s: the board was not found", path.name)
    if size is None or len(seen) < 8:
        raise LogError(f"The board was found in {len(seen)} pictures. At least 8 are needed, 15 to 30 are better")
    h, w = size
    miss, m, k, _, _ = cv2.calibrateCamera([board] * len(seen), seen, (w, h), None, None)
    numbers = [round(float(x), 6) for x in k.ravel()[:5]]
    got = Camera(
        size=[w, h],
        focal=[round(float(m[0, 0]), 3), round(float(m[1, 1]), 3)],
        center=[round(float(m[0, 2]), 3), round(float(m[1, 2]), 3)],
        distortion=numbers,
    )
    return got, float(miss), len(seen)
