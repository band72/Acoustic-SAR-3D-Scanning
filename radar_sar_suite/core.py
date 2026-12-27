"""Slider SAR processing: range compression, backprojection, autofocus and scoring.

Coordinates: x runs along the slider with 0 at its center, r is the distance from
the slider's axis. A straight slider cannot tell height from distance, so every
target appears at r = sqrt(y^2 + z^2).

Signal model for a round-trip delay tau, sample n:
    exp(2j*pi*((f_first + slope*n/rate)*tau - slope*tau^2/2))
"""

from __future__ import annotations

import dataclasses
import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

import numpy as np
from radar_range import NUM_RX, SPEED_OF_LIGHT, Profile, has_lost_packet, open_capture

C = SPEED_OF_LIGHT / 1.0003  # in air
PAD = 8  # range bins are this much finer than the samples need
FINE_PAD = 32  # used to locate targets, where reading between coarser bins would cost up to 2 mm
# Half-power widths after tapering, compared with cross_resolution() and Profile.resolution()
CROSS_WIDTH, RANGE_WIDTH = 1.30, 1.44
BLOCK = 32_768
# The first values of every simulated file, so that it can be recognized without its .json
MARK = np.frombuffer(b"SIMULATED SCAN", np.uint8).astype("<i2")
LONGEST_FRAME = 1.342  # s; from users on TI's forum, not from an AWR2243 document
WORKERS = max(1, min(8, (os.cpu_count() or 2) - 2))


def wavelength(p: Profile) -> float:
    return C / center_hz(p)


def center_hz(p: Profile) -> float:
    return p.first_sample_hz + p.slope * (p.samples - 1) / 2 / p.sample_rate


def rx_offsets(p: Profile) -> np.ndarray:
    """Receiver positions along the slider: half a wavelength apart on the AWR2243BOOST."""
    return np.arange(NUM_RX) * wavelength(p) / 2


@dataclass
class Scan:
    """Chirp-averaged echoes and the slider position of each frame."""

    profile: Profile
    echo: np.ndarray  # (frame, receiver, sample) complex64
    x: np.ndarray  # m along the slider
    y: np.ndarray  # m toward the scene
    good: np.ndarray  # False where network packets were lost
    delay_m: float = 0.0  # constant radar delay, as a distance
    rx_sign: int = 1  # -1 if the receivers run against the slider's motion
    info: dict = field(default_factory=dict)
    lift: np.ndarray | None = None  # m, the radar's height above the imaged surface in each frame; r then runs along that surface
    axis: np.ndarray | None = None  # direction of the row of receivers in each frame (x, outward, up); along x if not given

    @property
    def aperture(self) -> float:
        return float(np.ptp(self.x))

    @property
    def top(self) -> float:
        return 0.0 if self.lift is None else float(np.abs(self.lift).max())


def need_memory(size: float) -> None:
    """Refuse work that would not fit, before the computer slows to a halt."""
    try:
        with open("/proc/meminfo", encoding="ascii") as f:
            free = next(int(line.split()[1]) * 1024 for line in f if line.startswith("MemAvailable"))
    except (OSError, StopIteration, ValueError):
        return
    if size > 0.8 * free:
        raise ValueError(f"this needs {size / 1e9:.1f} GB of memory and {free / 1e9:.1f} GB is free. Use a shorter scan or a nearer area")


def even_track(frames: int, step: float) -> np.ndarray:
    return (np.arange(frames) - (frames - 1) / 2) * step


def load_scan(path: str, p: Profile, x: np.ndarray, y: np.ndarray | None = None, progress=lambda f: None, swap_iq: bool = False) -> Scan:
    data = open_capture(path, p)
    if len(x) != len(data):
        raise ValueError(f"the capture has {len(data)} frames but the track has {len(x)} positions")
    if len(data) < 8:
        raise ValueError("a scan needs at least 8 frames")
    need_memory(len(data) * NUM_RX * p.samples * 8)
    marked = np.array_equal(data[0].ravel()[:len(MARK)], MARK)
    echo, good = np.empty((len(data), NUM_RX, p.samples), np.complex64), np.ones(len(data), bool)
    for i, frame in enumerate(data):
        good[i] = not has_lost_packet(frame)
        mean = frame.mean(axis=0, dtype=np.float32)
        echo[i] = (mean[:, 0] + (-1j if swap_iq else 1j) * mean[:, 1]).T
        if i % 50 == 0:
            progress(i / len(data))
    if good.sum() < 8:
        raise ValueError("almost every frame has lost packets")
    return Scan(p, echo, np.asarray(x, float), np.zeros(len(x)) if y is None else np.asarray(y, float), good, info={"simulated": True} if marked else {})


def chirps_per_position(lines: np.ndarray, most: int = 64) -> int:
    """How many neighboring frames show the same slider position; more than 1 means the chirp count is set too low.

    lines: compressed range lines (receiver, frame, bin). The slider moves between real frames, but hardly
    between the chirps of one frame.
    """
    strong = np.argsort((np.abs(lines) ** 2).sum(axis=(0, 1)))[-8:]
    change = (np.abs(np.diff(lines[:, :, strong], axis=1)) ** 2).sum(axis=(0, 2))
    n, best, count = lines.shape[1], 4.0, 1
    for g in range(2, min(most, n // 8) + 1):
        if n % g == 0:
            last = np.arange(n - 1) % g == g - 1  # from one group to the next
            ratio = np.median(change[last]) / max(np.percentile(change[~last], 90), 1e-30)
            if ratio > best:
                best, count = ratio, g
    return count


def range_axis(p: Profile, pad: int = PAD) -> np.ndarray:
    n = p.samples * pad
    return np.arange(n) * p.max_range(C) / n


def range_lines(scan: Scan, far: float, pad: int = PAD) -> np.ndarray:
    """Compressed range lines (receiver, frame, bin) out to `far` meters.

    The phase is referred to the middle of the chirp, so values between bins interpolate well.
    """
    p, n = scan.profile, scan.profile.samples * pad
    keep = min(n, int(far / p.max_range(C) * n) + 3)
    need_memory(NUM_RX * len(scan.x) * keep * 8)
    turn = np.exp(2j * np.pi * np.arange(keep) * (p.samples - 1) / 2 / n).astype(np.complex64)
    window = np.hanning(p.samples).astype(np.float32)
    out = np.empty((NUM_RX, len(scan.x), keep), np.complex64)

    def work(i):
        out[:, i] = np.fft.fft(scan.echo[i] * window, n, axis=1)[:, :keep] * turn

    with ThreadPoolExecutor(WORKERS) as ex:
        list(ex.map(work, range(len(scan.x))))
    return out


def aperture_weights(scan: Scan) -> np.ndarray:
    """Taper the slider's ends to lower side lobes; frames with lost packets count as zero."""
    span = np.clip((scan.x - scan.x.mean()) / max(scan.aperture, 1e-9), -0.5, 0.5)
    return ((0.54 + 0.46 * np.cos(2 * np.pi * span)) * scan.good).astype(np.float32)


def _contributions(scan, lines, px, pr, pad=PAD):
    """What each frame adds to each pixel, one array (pixel, frame) per receiver."""
    p = scan.profile
    per_meter = p.samples * pad / (2 * p.max_range(C))  # range bins per meter of path
    # Phase in cycles is a*path + b*path^2; the second term is the chirp's own residual
    a, b = center_hz(p) / C, -0.5 * p.slope / C**2
    dy2 = np.square(pr[:, None] - scan.y)
    if scan.lift is not None:
        dy2 = dy2 + np.square(scan.lift)
    dx = px[:, None] - scan.x
    out = np.sqrt(dx * dx + dy2) + 2 * scan.delay_m
    start = np.arange(len(scan.x), dtype=np.int32) * lines.shape[2]
    for k, offset in enumerate(rx_offsets(p)):
        if scan.axis is None:
            path = np.square(dx - scan.rx_sign * offset)
            path += dy2
        else:  # the radar is turned, so its receivers also lie farther out or higher
            ax, ay, az = scan.rx_sign * offset * scan.axis.T
            path = np.square(dx - ax)
            path += np.square(pr[:, None] - scan.y - ay)
            path += np.square((0 if scan.lift is None else scan.lift) + az)
        np.sqrt(path, out=path)
        path += out
        cycles = (a + b * path) * path
        cycles -= np.rint(cycles)
        angle = (cycles * (-2 * np.pi)).astype(np.float32)
        path *= per_meter
        i = path.astype(np.int32)
        part = (path - i).astype(np.float32)
        i += start
        flat = lines[k].ravel()
        low = flat.take(i)
        value = flat.take(i + 1)
        value -= low
        value *= part
        value += low
        turn = np.empty(angle.shape, np.complex64)
        np.cos(angle, out=turn.real)
        np.sin(angle, out=turn.imag)
        value *= turn
        yield value


def backproject(scan: Scan, lines: np.ndarray, xs: np.ndarray, rs: np.ndarray, phase: np.ndarray | None = None, progress=lambda f: None) -> np.ndarray:
    """Form one complex image per receiver: (receiver, r, x)."""
    w = aperture_weights(scan).astype(np.complex64)
    if phase is not None:
        w = w * np.exp(1j * phase).astype(np.complex64)
    px, pr = np.tile(xs, len(rs)), np.repeat(rs, len(xs))
    image = np.empty((NUM_RX, len(px)), np.complex64)
    block = max(1, BLOCK // len(scan.x))  # small blocks stay in the processor's cache
    jobs = range(0, len(px), block)

    def work(a):
        for k, g in enumerate(_contributions(scan, lines, px[a:a + block], pr[a:a + block])):
            image[k, a:a + block] = g @ w

    with ThreadPoolExecutor(WORKERS) as ex:
        for done, _ in enumerate(ex.map(work, jobs)):
            if done % 64 == 0:
                progress(done / len(jobs))
    return image.reshape(NUM_RX, len(rs), len(xs))


def align_receivers(stack: np.ndarray) -> np.ndarray:
    """Phase of each receiver relative to the first, from the brightest parts of the image."""
    first = stack[0].astype(np.complex128)
    first /= np.abs(first).max() or 1
    weight = np.conj(first) * np.abs(first) ** 2
    return np.angle([np.sum(weight * s) for s in stack])


def combine(stack: np.ndarray, rx_phase: np.ndarray) -> np.ndarray:
    return np.tensordot(np.exp(-1j * rx_phase).astype(np.complex64), stack, 1)


def sharpness(image: np.ndarray) -> float:
    """Higher means better focused; independent of overall brightness."""
    power = np.abs(image.astype(np.complex128)) ** 2
    return float((power ** 2).sum() / power.sum() ** 2 * power.size)


def receiver_agreement(scan: Scan, result: dict, targets: list[dict]) -> tuple[float, float]:
    """How well the receivers agree across targets (0 to 1), as set up and with their order reversed."""
    if len(targets) < 2:
        return 1.0, 0.0
    px, pr = np.array([t["x"] for t in targets]), np.array([t["r"] for t in targets])
    w, out = aperture_weights(scan) * np.exp(1j * result["phase"]).astype(np.complex64), []
    for sign in (scan.rx_sign, -scan.rx_sign):
        v = np.array([g @ w for g in _contributions(dataclasses.replace(scan, rx_sign=sign), result["lines"], px, pr)])
        turn = v[1:] * np.conj(v[0])
        size = np.sqrt(np.abs(turn)) + 1e-30  # so that one strong target does not decide alone
        out.append(float((np.abs((turn / size).sum(axis=1)) / size.sum(axis=1)).mean()))
    return out[0], out[1]


def autofocus(scan: Scan, lines: np.ndarray, image: np.ndarray, rx_phase: np.ndarray, xs: np.ndarray, rs: np.ndarray, rows: int = 8) -> np.ndarray:
    """Estimate one phase correction per frame that makes the brightest rows sharpest.

    Maximizes the sum of |image|^4. That function is convex in the correction phasors, so each
    step (take the phase of the gradient) can only improve it. Smooth corrections are found first.
    A straight-line phase would only slide the image sideways, so it is removed.
    """
    energy = np.abs(image) ** 2
    score = (energy ** 2).sum(axis=1)
    chosen, gap = [], max(1, int(round(scan.profile.resolution(C) / (rs[1] - rs[0]))))
    for i in np.argsort(score)[::-1]:
        if score[i] < score.max() * 1e-4 or len(chosen) == rows:
            break
        if all(abs(i - j) >= gap for j in chosen):
            chosen.append(i)
    px, pr = np.tile(xs, len(chosen)), np.repeat(rs[chosen], len(xs))
    parts = np.array_split(np.arange(len(px)), max(1, len(px) * len(scan.x) // BLOCK))
    turn = np.exp(-1j * rx_phase).astype(np.complex64)

    def work(idx):
        return sum(turn[k] * g for k, g in enumerate(_contributions(scan, lines, px[idx], pr[idx])))

    with ThreadPoolExecutor(WORKERS) as ex:
        g = np.concatenate(list(ex.map(work, parts))) * aperture_weights(scan)
    g /= np.abs(g).max()
    z, n = np.ones(len(scan.x), np.complex64), len(scan.x)
    conj = np.conj(g.T)
    for width in (n / 16, n / 32, n / 64, n / 128, n / 256, 0):
        kernel = None
        if width >= 1:
            t = np.arange(-int(3 * width), int(3 * width) + 1)
            kernel = np.exp(-0.5 * (t / width) ** 2)
        for _ in range(12):
            value = g @ z
            grad = conj @ (value * np.abs(value) ** 2)
            if kernel is not None:
                grad = np.convolve(grad, kernel)[len(t) // 2:len(t) // 2 + n]
            z = np.where(np.abs(grad) > 0, np.exp(1j * np.angle(grad)), z).astype(np.complex64)
    ok = scan.good
    phase = np.interp(np.arange(n), np.flatnonzero(ok), np.unwrap(np.angle(z[ok])))
    return phase - np.polyval(np.polyfit(scan.x[ok], phase[ok], 1), scan.x)


def refine(scan: Scan, result: dict, targets: list[dict], xs: np.ndarray, rs: np.ndarray, near_x: float = 0.0, near_r: float = 0.0) -> list[dict]:
    """Locate each target by imaging a small patch around it, ever finer.

    Echoes off to the side are tilted across the pixels, which shifts positions read from the grid
    and can split one target into several. Those closer than near_x and near_r are merged.
    """
    if not targets:
        return []
    turn = np.exp(-1j * result["rx_phase"]).astype(np.complex64)
    w = aperture_weights(scan) * np.exp(1j * result["phase"]).astype(np.complex64)
    steps = np.linspace(-1, 1, 7)
    far = np.hypot(max(np.hypot(abs(t["x"]) + np.abs(scan.x).max(), t["r"] + np.abs(scan.y).max()) for t in targets), scan.top) + abs(scan.delay_m) + 0.2
    lines = range_lines(scan, float(far), FINE_PAD)

    def work(t):
        x, r, hx, hr = t["x"], t["r"], 1.5 * (xs[1] - xs[0]), 1.5 * (rs[1] - rs[0])
        for _ in range(9):
            px, pr = (x + hx * steps)[None, :].repeat(7, 0).ravel(), (r + hr * steps).repeat(7)
            power = np.abs(sum(turn[k] * (g @ w) for k, g in enumerate(_contributions(scan, lines, px, pr, FINE_PAD))))
            best = int(np.argmax(power))
            x, r, hx, hr = px[best], pr[best], hx * 0.5, hr * 0.5
        return dict(t, x=float(x), r=float(r))

    with ThreadPoolExecutor(WORKERS) as ex:
        found = list(ex.map(work, targets))
    kept = []
    for t in found:  # strongest first
        if not near_x or all(((t["x"] - k["x"]) / near_x) ** 2 + ((t["r"] - k["r"]) / near_r) ** 2 > 1 for k in kept):
            kept.append(t)
    return kept


def make_grid(scan: Scan, x0: float, x1: float, r0: float, r1: float, limit: int = 250_000) -> tuple[np.ndarray, np.ndarray, bool]:
    """Pixels fine enough for the resolution, or coarser (third value True) if that is too many."""
    if not (x1 > x0 and r1 > r0 > 0.2):
        raise ValueError("the image area must have positive size and start at least 0.2 m away")
    reach, corner = 0.95 * scan.profile.max_range(C), float(np.hypot(max(abs(x0), abs(x1)) + np.abs(scan.x).max(), r1))
    if corner > reach:
        raise ValueError(f"the far corner of the area is {corner:.1f} m from the slider's end, and this radar profile reaches {reach:.1f} m")
    dx = cross_resolution(scan.profile, scan.aperture, r0 + 0.25 * (r1 - r0)) / 2.5
    dr = scan.profile.resolution(C) / 2.5
    grow = max(1.0, ((x1 - x0) / dx * (r1 - r0) / dr / limit) ** 0.5)
    return np.linspace(x0, x1, int((x1 - x0) / dx / grow) + 2), np.linspace(r0, r1, int((r1 - r0) / dr / grow) + 2), grow > 1.3


def cross_resolution(p: Profile, aperture: float, r: float) -> float:
    """Along-slider resolution straight ahead at distance r (before tapering)."""
    if aperture <= 0:
        raise ValueError("the slider length must be more than zero")
    return wavelength(p) / 4 / np.sin(np.arctan(aperture / 2 / r))


def form_image(scan: Scan, xs: np.ndarray, rs: np.ndarray, focus: bool, progress=lambda f, t: None) -> dict:
    far = float(np.hypot(np.hypot(np.abs(xs).max() + np.abs(scan.x).max(), rs.max() + np.abs(scan.y).max()), scan.top)) + abs(scan.delay_m) + 0.1
    lines, share = range_lines(scan, far), 0.45 if focus else 0.95
    stack = backproject(scan, lines, xs, rs, progress=lambda f: progress(f * share, "Forming the image"))
    rx = align_receivers(stack)
    image = combine(stack, rx)
    out = {"image": image, "before": sharpness(image), "phase": np.zeros(len(scan.x)), "focused": False,
           "lines": lines, "rx_phase": rx, "warnings": []}
    out["after"] = out["before"]
    if focus:
        progress(0.45, "Estimating motion errors")
        phase = autofocus(scan, lines, image, rx, xs, rs)
        stack = backproject(scan, lines, xs, rs, phase, lambda f: progress(0.5 + f * 0.5, "Forming the corrected image"))
        rx = align_receivers(stack)
        better = combine(stack, rx)
        after = sharpness(better)
        out["tried"] = {"gain": after / out["before"], "contrast_db": contrast(better), "step_mm": largest_step(scan, phase)}
        if out["tried"]["contrast_db"] < MIN_CONTRAST:
            out["warnings"].append("Autofocus was not used: no target stands out clearly enough to focus on.")
        elif after < MIN_GAIN * out["before"]:
            out["warnings"].append("Autofocus was not used: the image was already about as sharp as it could make it.")
        else:
            out.update(image=better, after=after, phase=phase, rx_phase=rx, focused=True)
            if out["tried"]["step_mm"] > MAX_STEP_MM:
                out["warnings"].append(f"The wobble is too fast to follow with certainty: up to {out['tried']['step_mm']:.2f} mm between frames. "
                                       "The image can be sharp and still be shifted sideways by centimeters. Check it against a surveyed point.")
    return out


# From tests with known wobble: images were misplaced only above 0.9 mm per frame, and small gains made positions worse
MIN_CONTRAST, MIN_GAIN, MAX_STEP_MM = 30.0, 1.5, 0.7


def contrast(image: np.ndarray) -> float:
    """Brightest pixel above the typical one, in dB."""
    size = np.abs(image)
    return float(20 * np.log10(size.max() / max(float(np.median(size)), 1e-12)))


def largest_step(scan: Scan, phase: np.ndarray) -> float:
    """Largest corrected movement from one good frame to the next, in mm. Half a wavelength more or less looks the same."""
    return float(np.abs(np.diff(phase[scan.good])).max() * wavelength(scan.profile) / (4 * np.pi) * 1000)


def find_targets(image: np.ndarray, xs: np.ndarray, rs: np.ndarray, near_x: float, near_r: float, floor_db: float = 25.0, limit: int = 60) -> list[dict]:
    """Bright, separate peaks, located between pixels. floor_db is the depth below the brightest."""
    db = 20 * np.log10(np.abs(image) + 1e-12)
    noise, top = float(np.median(db)), float(db.max())
    c = db[1:-1, 1:-1]
    peak = (c >= db[:-2, 1:-1]) & (c > db[2:, 1:-1]) & (c >= db[1:-1, :-2]) & (c > db[1:-1, 2:]) & (c > max(top - floor_db, noise + 12))
    found = []
    for i, j in sorted(np.argwhere(peak) + 1, key=lambda q: -db[q[0], q[1]]):
        def between(a, b, c3):
            return 0.5 * (a - c3) / min(a - 2 * b + c3, -1e-9)
        x = xs[j] + between(*db[i, j - 1:j + 2]) * (xs[1] - xs[0])
        r = rs[i] + between(*db[i - 1:i + 2, j]) * (rs[1] - rs[0])
        if all(((x - t["x"]) / near_x) ** 2 + ((r - t["r"]) / near_r) ** 2 > 1 for t in found):
            found.append({"x": float(x), "r": float(r), "db": float(db[i, j] - top), "width": _width(db[i], j, xs)})
            if len(found) == limit:
                break
    return found


def _width(row: np.ndarray, j: int, xs: np.ndarray) -> float | None:
    """Half-power width along the slider."""
    def edge(step):
        k = j
        while 0 < k + step < len(row) - 1 and row[k] > row[j] - 3.01:
            k += step
        if row[k] > row[j] - 3.01:
            return None
        return abs(k - j) - (row[j] - 3.01 - row[k]) / (row[k - step] - row[k])
    a, b = edge(-1), edge(1)
    return None if a is None or b is None else float((a + b) * (xs[1] - xs[0]))


def compare(found: list[dict], survey: list[dict], reach: float = 0.25) -> dict:
    """Pair each surveyed point with at most one detected target within `reach` meters."""
    from scipy.optimize import linear_sum_assignment
    points = [dict(s, r=float(np.hypot(s["y"], s.get("z", 0.0)))) for s in survey]
    cost = np.array([[np.hypot(f["x"] - s["x"], f["r"] - s["r"]) for f in found] for s in points]).reshape(len(points), len(found))
    pairs = dict(zip(*linear_sum_assignment(np.where(cost <= reach, cost, 1e3)))) if cost.size else {}
    rows = []
    for i, s in enumerate(points):
        row = {"name": s["name"], "x": s["x"], "r": s["r"], "found": False}
        if i in pairs and cost[i, pairs[i]] <= reach:
            f = found[pairs[i]]
            row.update(found=True, dx=f["x"] - s["x"], dr=f["r"] - s["r"], error=float(cost[i, pairs[i]]))
        rows.append(row)
    e = np.array([[r["dx"], r["dr"]] for r in rows if r["found"]])
    rms = (lambda v: float(np.sqrt(np.mean(v ** 2)))) if len(e) else (lambda v: None)
    shift = e.mean(axis=0) if len(e) else np.zeros(2)
    return {"rows": rows, "matched": len(e), "rmse": rms(np.hypot(*e.T)) if len(e) else None,
            # A shift common to all points comes from the setup: start time, antenna position or radar delay
            "shift_x": float(shift[0]) if len(e) else None, "shift_r": float(shift[1]) if len(e) else None,
            "rmse_after_shift": rms(np.hypot(*(e - shift).T)) if len(e) > 2 else None,
            "rmse_x": rms(e[:, 0]) if len(e) else None, "rmse_r": rms(e[:, 1]) if len(e) else None}


def beam(elevation: np.ndarray) -> np.ndarray:
    """Two-way antenna loss with elevation, as an amplitude: 28 degrees wide at half power."""
    return np.exp(-4 * np.log(2) * (np.asarray(elevation) / np.radians(28)) ** 2)


def reflectivity(power: np.ndarray, xs: np.ndarray, rs: np.ndarray, area: tuple[float, float, float, float], reference: tuple[float, float], cross_section: float,
                 below: float, reference_below: float) -> dict:
    """Backscatter of a flat, level surface (dB per unit of area) against a reflector of known cross-section.

    area: x0, x1, r0, r1 of the surface. below: how far the surface lies under the slider, in meters.
    Energy is added up rather than read at the peak, so blur does not matter.
    """
    x0, x1, r0, r1 = area
    if not (x1 > x0 and r1 > r0 > below > 0):
        raise ValueError("the area must have positive size and be farther away than the slider's height")
    if not 0 <= reference_below < reference[1]:
        raise ValueError("the reflector cannot be farther below the slider than its distance from it")
    if max(below / r0, reference_below / reference[1]) > np.sin(np.radians(35)):  # the antenna is 38 dB weaker there
        raise ValueError("the area and the reflector must lie less than 35 degrees below the slider. Farther down the antenna sees too little")
    grid_x, grid_r = np.meshgrid(xs, rs)
    # Echoes fall with r^4 in power, and a point's blur grows with r
    even = power * grid_r ** 3
    near = (np.abs(grid_x - reference[0]) < 0.15) & (np.abs(grid_r - reference[1]) < 0.15)
    patch = (grid_x >= x0) & (grid_x <= x1) & (grid_r >= r0) & (grid_r <= r1)
    if (near & patch).any():
        raise ValueError("the area must stay at least 15 cm away from the reflector")
    if near.sum() < 20 or patch.sum() < 200:
        raise ValueError("the reflector and the area must both lie inside the image, and the area must be larger")
    ring = (np.abs(grid_x - reference[0]) < 0.3) & (np.abs(grid_r - reference[1]) < 0.3) & ~near
    strong = even[near].sum() - np.median(even[ring]) / np.log(2) * near.sum()
    if strong < 0.5 * even[near].sum():
        raise ValueError("the reflector does not stand out from its surroundings")
    strong /= beam(np.arcsin(reference_below / reference[1])) ** 2
    ground = grid_r / np.sqrt(grid_r ** 2 - below ** 2 + 1e-9)  # surface per unit of image
    seen = beam(np.arcsin(np.clip(below / grid_r, 0, 1))) ** 2
    sigma = cross_section * even[patch].sum() / strong / ((ground * seen)[patch].sum() * (xs[1] - xs[0]) * (rs[1] - rs[0]))
    r = (r0 + r1) / 2
    return {"db": float(10 * np.log10(sigma)), "incidence_deg": float(np.degrees(np.arccos(below / r))), "looks": int(patch.sum() / 6)}


def plan(p: Profile, length: float, speed: float, frame_s: float, distance: float, angle_deg: float) -> dict:
    """Expected performance of a slider scan, with the problems it would have."""
    if min(length, speed, frame_s, distance) <= 0 or not 0 < angle_deg < 90:
        raise ValueError("all values must be more than zero, and the view angle below 90 degrees")
    if speed * frame_s < 1e-6:
        raise ValueError("the radar moves less than 0.001 mm per frame. Use a higher speed or a longer frame period")
    step, frames = speed * frame_s, int(length / (speed * frame_s)) + 1
    lam = wavelength(p)
    # Four receivers fill in between frames, but the scan must also work with one
    need = lam / 4 / np.sin(np.radians(angle_deg))
    out = {"frames": frames, "step": step, "max_step": need, "seconds": frames * frame_s, "bytes": frames * p.frame_bytes,
           "cross": CROSS_WIDTH * cross_resolution(p, length, distance), "range": RANGE_WIDTH * p.resolution(C), "tolerance": lam / 16, "wavelength": lam,
           "max_range": 0.95 * p.max_range(C), "problems": []}
    if step > need:
        out["problems"].append(f"The radar moves {step * 1000:.2f} mm per frame. Above {need * 1000:.2f} mm, false copies of targets appear. Slow the slider or shorten the frame period.")
    if frames > 65535:
        out["problems"].append("The radar can record at most 65,535 frames in one scan.")
    if frames < 8:
        out["problems"].append("The scan needs at least 8 frames.")
    if distance > out["max_range"]:
        out["problems"].append(f"This radar profile reaches {out['max_range']:.1f} m.")
    if frame_s < p.chirps * 0.25e-3 + 0.5e-3:
        out["problems"].append("The frame period is too short for the chirps in it.")
    if frame_s > LONGEST_FRAME:
        out["problems"].append(f"The radar chip probably cannot wait more than about {LONGEST_FRAME * 1000:,.0f} ms between frames. Shorten the frame period or raise the speed.")
    if p.frame_bytes / frame_s > 40e6:
        out["problems"].append("The data rate is too high for the capture card.")
    return out
