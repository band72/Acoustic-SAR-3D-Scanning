"""Adjusts every pose of a drive at once so that all readings fit as well as possible.

RTK from both sides of a gap repairs the path inside it. The solve also finds three hidden errors:
the gyroscope's steady error, the camera's clock error and RTK's clock error.

Each pose is linked only to nearby ones, so the matrix has a narrow band of nonzero numbers and the work
grows in step with the length of the drive. This is the algorithm of simulations/radar_odometry/radar_odometry.js
(solveDrive), written for arrays. The tests compare the two number by number.
"""

from __future__ import annotations

import dataclasses

import numpy as np
from numpy.typing import NDArray
from scipy.linalg import LinAlgError, cho_solve_banded, cholesky_banded

from .config import Config
from .geometry import Array, exp, mul, robust_weight, wrap

Index = NDArray[np.int64]
ROUNDS = 5
RTK_WIDTH = (56.0, 56.0, 28.0, 12.0, 5.6)  # times the RTK error: how far off a fix may be, tighter every round
GYRO_BIAS = np.radians(1.0)  # rad/s, likely size of the gyroscope's steady error
COAST_MS = 0.3  # m/s, error of a speed that is only carried over
LOST_TURN_DEGS = 10.0  # °/s, error of the turn rate during a lost scan
RADAR_FIT_M = 2.0  # m, width of the robust weight for radar distances
CAMERA_FLOOR_DEG = 0.03  # °, added to the camera error: features are not perfect points
CHUNK = 2048  # track pieces handled at once, to limit memory


class SolveError(RuntimeError):
    """The readings do not determine a path."""


@dataclasses.dataclass(slots=True)
class Drive:
    """All readings of a drive, one row per scan."""

    speed: Array
    sure: NDArray[np.bool_]  # False: the speed is only carried over
    gyro: Array
    lost: NDArray[np.bool_]  # True: the scan never arrived and was filled in
    rtk: Array  # x, y, heading; NaN when there is no fix
    # Camera sightings, one row each. A piece is part of one feature's track.
    piece: Index
    frame: Index
    bearing: Array
    far: Array  # radar distance in that direction, 0 if none
    moving: Array  # votes that the feature is on something moving


@dataclasses.dataclass(slots=True)
class Solution:
    path: Array
    hidden: Array  # gyroscope error (rad/s), camera delay (s), RTK delay (s)
    share: float  # of the RTK fixes that agree with the path


def steady_speed(v: Array, jump: float) -> Array:
    """A car cannot jump in speed: replace a value far from the middle one of its 7 neighbours by that value."""
    n = len(v)
    around = np.arange(n)[:, None] + np.arange(-3, 4)
    inside = (around >= 0) & (around < n)
    near = np.sort(np.where(inside, v[np.clip(around, 0, n - 1)], np.inf), axis=1)
    middle = near[np.arange(n), inside.sum(axis=1) // 2]
    return np.where(np.abs(v - middle) > jump, middle, v)


class _Normal:
    """The equations H x = g for the poses, plus three columns for the hidden errors."""

    def __init__(self, n: int, band: int, hidden: Array, cfg: Config) -> None:
        self.n, self.band = n, band
        self.wide = n + band  # room for track pieces that would reach past the last scan; those numbers are 0
        self.ab = np.zeros(self.wide * band)  # lower band: number (i, j) is at (i - j) * wide + j
        self.g = np.zeros(n)
        self.h = np.zeros((3, n))
        self.c = 1 / np.square([GYRO_BIAS, cfg.camera_clock_s, cfg.rtk_clock_s])
        self.q = -hidden * self.c

    def matrix(self, i: Index, j: Index, value: Array) -> None:
        self.ab += np.bincount((i - j) * self.wide + j, value, self.ab.size)

    def add(self, at: Index, slope: Array, miss: Array, weight: Array, k: int = 0, hidden: Array | None = None) -> None:
        """One row per reading: at holds its unknowns in rising order, slope how its miss changes with each."""
        ws = weight[:, None] * slope
        self.g -= np.bincount(at.ravel(), (ws * miss[:, None]).ravel(), self.n)
        a, b = np.tril_indices(at.shape[1])
        self.matrix(at[:, a].ravel(), at[:, b].ravel(), (ws[:, a] * slope[:, b]).ravel())
        if hidden is not None:
            self.h[k] += np.bincount(at.ravel(), (ws * hidden[:, None]).ravel(), self.n)
            self.c[k] += weight @ np.square(hidden)
            self.q[k] -= weight @ (hidden * miss)

    def solve(self) -> tuple[Array, Array]:
        try:
            chol = cholesky_banded(self.ab.reshape(self.band, self.wide)[:, : self.n], lower=True)
            y = cho_solve_banded((chol, True), np.column_stack([self.g, self.h.T]))
            fix = np.linalg.solve(np.diag(self.c) - self.h @ y[:, 1:], self.q - self.h @ y[:, 0])
        except (LinAlgError, ValueError) as e:  # ValueError: a number that is not finite
            raise SolveError("The readings do not determine a path") from e
        return y[:, 0] - y[:, 1:] @ fix, fix


@dataclasses.dataclass(slots=True)
class _Tracks:
    """Camera track pieces as rectangles, one row per piece. Column k belongs to scan start + k.

    Rows are sorted by start, because pieces that start together touch the same block of the matrix.
    """

    start: Index
    mask: NDArray[np.bool_]
    frame: Index
    bearing: Array
    far: Array


def _gather(d: Drive, longest: int) -> list[_Tracks]:
    if not len(d.piece):
        return []
    order = np.lexsort((d.frame, d.piece))
    piece, frame = d.piece[order], d.frame[order]
    begin = np.flatnonzero(np.diff(piece, prepend=piece[0] - 1))
    size = np.diff(begin, append=len(piece))
    still = np.add.reduceat(d.moving[order], begin) <= 0
    seen = np.add.reduceat((d.far[order] > 0).astype(int), begin) >= 2
    kept = np.flatnonzero(still & seen & (size >= 6))
    kept = kept[np.argsort(frame[begin[kept]], kind="stable")]
    out = []
    for lo in range(0, len(kept), CHUNK):
        now = kept[lo : lo + CHUNK]
        start, count = frame[begin[now]], size[now]
        row = np.repeat(np.arange(len(now)), count)
        pick = np.repeat(begin[now] - np.cumsum(count) + count, count) + np.arange(count.sum())
        at, shape = (row, frame[pick] - start[row]), (len(now), longest)
        t = _Tracks(start, np.zeros(shape, bool), np.zeros(shape, np.int64), np.zeros(shape), np.zeros(shape))
        t.mask[at] = True
        for into, values in ((t.frame, d.frame), (t.bearing, d.bearing), (t.far, d.far)):
            into[at] = values[order][pick]
        out.append(t)
    return out


def _add_motion(eq: _Normal, x: Array, v: Array, d: Drive, hidden: Array, dt: float, cfg: Config) -> None:
    """Speed, no sideways slip, and turn rate, each averaged over the step between two scans."""
    n = len(x)
    p, o, one = x[:-1], x[1:], np.ones(n - 1)
    turn = wrap(o[:, 2] - p[:, 2])
    co, si = np.cos(p[:, 2] + turn / 2), np.sin(p[:, 2] + turn / 2)
    dx, dy = o[:, 0] - p[:, 0], o[:, 1] - p[:, 1]
    ahead, side = co * dx + si * dy, co * dy - si * dx
    at = 3 * np.arange(1, n)[:, None] + np.arange(-3, 3)
    sure = d.sure[1:] & d.sure[:-1]
    speed_error = np.where(sure, cfg.speed_ms, COAST_MS) * dt
    miss = ahead - (v[:-1] + v[1:]) / 2 * dt * (1 - turn * turn / 24)
    eq.add(at, np.column_stack([-co, -si, side / 2, co, si, side / 2]), miss, 1 / speed_error**2)
    slip = np.full(n - 1, 1 / (cfg.slip_ms * dt) ** 2)
    eq.add(at, np.column_stack([si, -co, -ahead / 2, -si, co, -ahead / 2]), side, slip)
    lost = d.lost[1:] | d.lost[:-1]
    turn_error = np.radians(np.where(lost, LOST_TURN_DEGS, cfg.turn_degs)) * dt
    miss = turn - ((d.gyro[:-1] + d.gyro[1:]) / 2 - hidden[0]) * dt
    eq.add(at[:, [2, 5]], np.column_stack([-one, one]), miss, 1 / turn_error**2, 0, dt * one)


def _add_rtk(
    eq: _Normal, x: Array, v: Array, d: Drive, hidden: Array, dt: float, cfg: Config, round_: int
) -> float | None:
    """Compare each fix with where the car was when it was really measured. Returns the share that agree."""
    i = np.flatnonzero(np.isfinite(d.rtk[:, 0]))
    i = i[i > 0]
    if not len(i):
        return None
    position, heading = max(cfg.rtk_m, 0.005), np.radians(max(cfg.rtk_deg, 0.05))
    late, o, fix = hidden[2], x[i], d.rtk[i]
    speed = v[i] + (v[i - 1] - v[i]) * late / (2 * dt)
    turn = d.gyro[i] - hidden[0]
    then = mul(o, exp(-late * np.column_stack([speed, np.zeros(len(i)), turn])))
    ex, ey, et = then[:, 0] - fix[:, 0], then[:, 1] - fix[:, 1], wrap(then[:, 2] - fix[:, 2])
    trust = robust_weight(np.hypot(ex, ey), RTK_WIDTH[round_] * position)  # a false fix fits nothing else
    w, one, h = trust / position**2, np.ones(len(i)), 3 * i + 2
    slope = np.column_stack([one, o[:, 1] - then[:, 1]])
    eq.add(np.column_stack([3 * i, h]), slope, ex, w, 2, -speed * np.cos(then[:, 2]))
    slope = np.column_stack([one, then[:, 0] - o[:, 0]])
    eq.add(np.column_stack([3 * i + 1, h]), slope, ey, w, 2, -speed * np.sin(then[:, 2]))
    eq.add(h[:, None], one[:, None], et, robust_weight(et, 4 * heading) / heading**2, 2, -turn)
    return float(np.mean(trust > 0.25))


def _cross(x: Array, y: Array, h: Array, w: Array, far: Array, wf: Array) -> tuple[Array, Array, NDArray[np.bool_]]:
    """Where the lines of sight of each piece cross, by least squares."""
    c, s, wf = np.cos(h), np.sin(h), np.where((far != 0) & (w > 0), wf, 0.0)
    miss, reach = c * y - s * x, c * x + s * y + far
    a = (w * s * s + wf * c * c).sum(axis=1)
    b = ((wf - w) * s * c).sum(axis=1)
    d = (w * c * c + wf * s * s).sum(axis=1)
    e = (wf * c * reach - w * s * miss).sum(axis=1)
    f = (w * c * miss + wf * s * reach).sum(axis=1)
    det = a * d - b * b
    ok = det >= 1e-9 * (a + d) ** 2
    det = np.where(ok, det, 1.0)
    return (d * e - b * f) / det, (a * f - b * e) / det, ok & (a + d > 0)


def _add_camera(
    eq: _Normal, x: Array, v: Array, d: Drive, tracks: list[_Tracks], hidden: Array, cfg: Config, first: bool
) -> None:
    """Features seen by the camera. Their positions are unknown too, so they are solved for and removed (Schur)."""
    sigma, wr, lever = (
        np.radians(np.hypot(cfg.camera_deg, CAMERA_FLOOR_DEG)),
        1 / cfg.radar_range_m**2,
        cfg.camera_ahead_m,
    )
    turn = d.gyro - hidden[0]
    shot = mul(x, exp(hidden[1] * np.column_stack([v, np.zeros(len(x)), turn])))  # when each picture was really taken
    rows, cols = np.tril_indices(min(3 * cfg.track_scans, eq.band))
    spots = (rows - cols) * eq.wide + cols
    for t in tracks:
        used, f, count = t.mask, t.frame, t.mask.sum(axis=1)
        co, si = np.cos(shot[f, 2]), np.sin(shot[f, 2])
        cx, cy, head = shot[f, 0] + lever * co, shot[f, 1] + lever * si, shot[f, 2] + t.bearing
        far = np.where(t.far > 0, t.far - v[f] * hidden[1] * np.cos(t.bearing), 0.0) * used
        ch, sh = np.cos(head), np.sin(head)
        w = used.astype(float)
        wf = wr * w
        px, py, ok = _cross(cx, cy, head, w, far, wf)

        def gap(
            px: Array, py: Array, cx: Array = cx, cy: Array = cy, ch: Array = ch, sh: Array = sh
        ) -> tuple[Array, Array]:
            dx, dy = px[:, None] - cx, py[:, None] - cy
            r = np.maximum(2.0, np.hypot(dx, dy))
            return (ch * dy - sh * dx) / r, r

        for _ in range(4 if first else 2):
            e, r = gap(px, py)
            w = used * robust_weight(e, 3 * sigma) / np.square(sigma * r)
            off = np.where(far != 0, r - far, 0.0)
            wf = used * robust_weight(off, RADAR_FIT_M) * wr / np.sqrt(count)[:, None]
            px, py, now = _cross(cx, cy, head, w, far, wf)
            ok &= now
        good = (used & (robust_weight(gap(px, py)[0], 3 * sigma) > 0.5)).sum(axis=1)
        ok &= (good >= 5) & (good >= 0.7 * count)  # a moving feature does not fit one point
        if not ok.any():
            continue
        start, used, f, co, si = t.start[ok], used[ok], f[ok], co[ok], si[ok]
        head, far, wf, cx, cy = head[ok], far[ok], wf[ok], cx[ok], cy[ok]
        dx, dy = px[ok, None] - cx, py[ok, None] - cy
        r2 = np.where(used, dx * dx + dy * dy, 1.0)
        r, lx, ly = np.sqrt(r2), -lever * si, lever * co

        gx, gy = -dy / r2, dx / r2  # direction
        e1 = wrap(np.arctan2(dy, dx) - head)
        w1 = used * robust_weight(e1, 3 * sigma) / sigma**2
        j1 = np.stack([-gx, -gy, -1 - gx * lx - gy * ly], axis=-1)
        clock = -(gx * co + gy * si) * v[f] + j1[..., 2] * turn[f]
        ux, uy = dx / r, dy / r  # distance from radar
        e2, w2 = r - far, np.where(far != 0, wf, 0.0)
        j2 = np.stack([-ux, -uy, -ux * lx - uy * ly], axis=-1)

        unknown = 3 * f[..., None] + np.arange(3)
        for slope, miss, weight, hid in ((j1, e1, w1, clock), (j2, e2, w2, None)):
            hid = None if hid is None else hid[used]
            eq.add(unknown[used], slope[used], miss[used], weight[used], 1, hid)

        a = (w1 * gx * gx + w2 * ux * ux).sum(axis=1)
        b = (w1 * gx * gy + w2 * ux * uy).sum(axis=1)
        c = (w1 * gy * gy + w2 * uy * uy).sum(axis=1)
        right = np.stack([(w1 * gx * e1 + w2 * ux * e2).sum(axis=1), (w1 * gy * e1 + w2 * uy * e2).sum(axis=1)], axis=1)
        delay = np.stack([(w1 * gx * clock).sum(axis=1), (w1 * gy * clock).sum(axis=1)], axis=1)
        det = a * c - b * b
        inverse = np.stack([np.stack([c, -b], axis=1), np.stack([-b, a], axis=1)], axis=1) / det[:, None, None]
        link = np.stack(  # from each pose to the feature: (piece, pose number, 2)
            [
                (w1 * gx)[..., None] * j1 + (w2 * ux)[..., None] * j2,
                (w1 * gy)[..., None] * j1 + (w2 * uy)[..., None] * j2,
            ],
            axis=-1,
        ).reshape(len(a), -1, 2)
        part, live = link @ inverse, np.repeat(used, 3, axis=1)
        at = unknown.reshape(len(a), -1)[live]
        eq.g += np.bincount(at, (part @ right[..., None])[..., 0][live], eq.n)
        eq.h[1] -= np.bincount(at, (part @ delay[..., None])[..., 0][live], eq.n)
        eq.c[1] -= np.einsum("ku,kuv,kv->", delay, inverse, delay)
        eq.q[1] += np.einsum("ku,kuv,kv->", delay, inverse, right)
        # link @ inverse @ link.T, summed over all pieces that start at the same scan
        root = np.sqrt(inverse[:, 0, 0])
        skew = inverse[:, 0, 1] / root
        half = np.stack([root, np.zeros(len(a)), skew, np.sqrt(1 / c)], axis=1).reshape(-1, 2, 2)
        side = (link @ half).swapaxes(1, 2)
        groups = np.flatnonzero(np.diff(start, prepend=-1))
        for lo, hi in zip(groups, np.append(groups[1:], len(start)), strict=True):
            block = side[lo:hi].reshape(-1, side.shape[2])
            eq.ab[spots + 3 * start[lo]] -= (block.T @ block)[rows, cols]


def solve(
    path: Array, d: Drive, dt: float, cfg: Config, hidden: Array, start_error: float, rounds: int = ROUNDS
) -> Solution:
    """Improve path, shape (scans, 3). hidden: where to start looking for the hidden errors, from an earlier solve.

    start_error says how well the first pose is known (m and rad). A path that is nearly right needs only the last
    rounds.
    """
    x, hidden = path.copy(), hidden.copy()
    if len(x) < 2:
        return Solution(x, hidden, 1.0)
    v, tracks, share = steady_speed(d.speed, cfg.speed_jump_ms), _gather(d, cfg.track_scans), 1.0
    first = max(0, ROUNDS - rounds)
    for round_ in range(first, ROUNDS):
        eq = _Normal(x.size, min(max(3 * cfg.track_scans, 6), x.size), hidden, cfg)
        miss = x[0] - path[0]
        miss[2] = wrap(miss[2])
        eq.add(np.arange(3)[:, None], np.ones((3, 1)), miss, np.full(3, 1 / start_error**2))
        _add_motion(eq, x, v, d, hidden, dt, cfg)
        agree = _add_rtk(eq, x, v, d, hidden, dt, cfg, round_)
        share = 1.0 if agree is None else agree
        _add_camera(eq, x, v, d, tracks, hidden, cfg, round_ == first)
        step, fix = eq.solve()
        x += step.reshape(-1, 3)
        hidden += fix
    x[:, 2] = wrap(x[:, 2])
    return Solution(x, hidden, share)
