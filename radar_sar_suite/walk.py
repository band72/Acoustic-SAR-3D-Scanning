"""A radar carried past a scene while walking: simulated echoes, imaging in short pieces, and one joined map.

The person walks along x and the radar looks sideways, along y. Each short piece of the walk works like a slider.
Its positions come from a tracker (for example a laser scanner with a motion sensor), which makes two kinds of error:
    drift    slow, over seconds: it moves and turns whole pieces, so points land in the wrong place
    jitter   quick, within a piece: it blurs the image, and autofocus can remove part of it

Surveyed reflectors along the route can take out most of the drift: see correct().

The radar's height above the ground is taken from the tracker, so every pixel lies on the ground.

The radar also turns in the hand. It sits a little below the tracker, so turning moves it: carry() works out where it was
from the tracker's angles. Turning also moves the receivers and points the antenna elsewhere.

Left out: uneven ground, timing errors between radar and tracker, and multiple bounces. Real walks will be worse.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from . import core
from .core import C, NUM_RX, WORKERS, Profile, Scan
from .simulate import Tones

CARRY = 1.2  # m, height of the radar above the ground
STEPS = 1.9  # steps per second
PIECE = 0.6  # m of walking in one image
VIEW = 25.0  # degrees to each side that the pieces use
AREA = (2.5, 6.5)  # m beside the path that are mapped
DRIFT_S, JITTER_S = 2.0, 0.05  # how long tracking errors last (one sigma of the smoothing)
DOWN = 17.0  # degrees that the radar points below level
REACH = 0.25  # m, a point this close to a reflector counts as finding it


@dataclass
class Walk:
    profile: Profile
    echo: np.ndarray  # (frame, receiver, sample) complex64
    time: np.ndarray  # s, middle of each chirp
    path: np.ndarray  # true x, y, z of the radar at those times
    turned: np.ndarray  # true rotation of the radar at those times (frame, 3, 3); its first column is the row of receivers
    targets: list[dict]  # reflectors, all on the ground (z = 0)
    delay_m: float


def smooth_noise(frames: int, width: float, rng: np.random.Generator) -> np.ndarray:
    """Three columns of random movement with an RMS of 1 that change over about `width` frames."""
    half = int(np.ceil(4 * width))
    kernel = np.exp(-0.5 * (np.arange(-half, half + 1) / max(width, 1e-6)) ** 2)
    kernel /= np.sqrt(np.sum(kernel ** 2))
    noise = rng.normal(size=(3, frames + 2 * half))
    return np.array([np.convolve(row, kernel, "valid") for row in noise]).T


def gait(t: np.ndarray, speed: float, sway: float, rng: np.random.Generator) -> np.ndarray:
    """Where a walking person's hands carry the radar: uneven speed, bobbing with each step, swaying with each pair, and a tremor."""
    a, w = rng.uniform(0, 2 * np.pi, 9), 2 * np.pi * STEPS
    x = speed * t + 0.08 * speed / w * np.sin(w * t + a[0])
    y = sway * 0.75 * np.sin(w / 2 * t + a[1]) + sway * 0.15 * np.sin(w * t + a[2])
    z = CARRY + sway * np.sin(w * t + a[3]) + sway * 0.2 * np.sin(2 * w * t + a[4])
    tremor = [0.0003 * np.sin(2 * np.pi * f * t + p) for f, p in zip((8.3, 9.1, 9.7), a[5:8])]
    return np.array([x, y, z]).T + np.array(tremor).T


def turning(t: np.ndarray, size: float, rng: np.random.Generator) -> np.ndarray:
    """How the radar turns in the hand, as rotation matrices: with each step, with each pair of steps, and slowly. size in degrees."""
    a, w = rng.uniform(0, 2 * np.pi, 9), 2 * np.pi * STEPS
    sideways = 0.8 * np.sin(w / 2 * t + a[0]) + 0.2 * np.sin(w * t + a[1]) + 0.4 * np.sin(2 * np.pi * 0.3 * t + a[2])
    updown = 0.7 * np.sin(w * t + a[3]) + 0.3 * np.sin(2 * np.pi * 0.4 * t + a[4])
    rolling = 0.6 * np.sin(w / 2 * t + a[5]) + 0.2 * np.sin(w * t + a[6])
    return rotations(size * np.array([sideways, updown, rolling]).T)


def rotations(degrees: np.ndarray) -> np.ndarray:
    """Matrices for turning sideways, up or down, and rolling (columns)."""
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler("ZXY", degrees, degrees=True).as_matrix()


def scene(length: float, rng: np.random.Generator) -> tuple[np.ndarray, list[dict]]:
    """Reflectors about every 80 cm along the walk, and weak ground clutter. Returns points (x, y, z, amplitude) and the reflectors."""
    n = max(3, int(length / 0.8))
    x = (np.arange(n) + 0.5) / n * length + rng.uniform(-0.15, 0.15, n)
    y = np.array([3.0, 4.6, 5.8, 3.8])[np.arange(n) % 4] + rng.uniform(-0.2, 0.2, n)
    many = int(45 * (length + 6))
    ground = np.column_stack([rng.uniform(-3, length + 3, many), rng.uniform(1.5, 9, many), np.zeros(many), rng.rayleigh(0.02, many)])
    targets = [{"name": f"Reflector {i + 1}", "x": float(a), "y": float(b)} for i, (a, b) in enumerate(zip(x, y))]
    return np.vstack([np.column_stack([x, y, np.zeros(n), np.ones(n)]), ground]), targets


def simulate(p: Profile, length: float = 5.0, speed: float = 1.2, frame_s: float = 0.001, sway: float = 0.02, noise: float = 60.0,
             turn: float = 0.0, delay_m: float = 0.012, seed: int = 1, progress=lambda f: None) -> Walk:
    """Echoes of a walk past the scene. One chirp per frame, and the radar keeps moving during each chirp."""
    if not (2 <= length <= 15 and 0.2 <= speed <= 3 and 0 <= sway <= 0.06):
        raise ValueError("the walk must be 2 to 15 m long, at 0.2 to 3 m/s, with 0 to 60 mm of bobbing")
    if not 0 <= turn <= 15:
        raise ValueError("the radar can turn by 0 to 15 degrees")
    if frame_s < 0.00075:
        raise ValueError("the frame period must be at least 0.75 ms")
    widest = core.wavelength(p) / 4 / np.sin(np.radians(VIEW))
    if 1.08 * speed * frame_s > widest:
        raise ValueError(f"at that speed the radar moves too far between frames. Use a frame period of {widest / speed / 1.08 * 1000:.2f} ms or less")
    rng = np.random.default_rng([seed, 7])
    points, targets = scene(length, rng)
    frames, chirp = int(length / speed / frame_s) + 1, p.samples / p.sample_rate
    core.need_memory(frames * NUM_RX * p.samples * 8)
    start = np.arange(frames) * frame_s
    # The same random walk at the start, middle and end of every chirp
    state = rng.bit_generator.state
    path, turned = [], []
    for t in (start, start + chirp / 2, start + chirp):
        turned.append(turning(t, turn, np.random.default_rng([seed, 12])))
        rng.bit_generator.state = state
        path.append(gait(t, speed, sway, rng))
    offsets, rx_phase, tones, seeds = core.rx_offsets(p), rng.uniform(-np.pi, np.pi, NUM_RX), Tones(p.samples), np.random.SeedSequence([seed, 8]).spawn(frames)
    echo = np.empty((frames, NUM_RX, p.samples), np.complex64)

    def delays(at, matrix):
        d = points[:, :3] - at
        tx = np.linalg.norm(d, axis=1)
        return d, tx, [(tx + np.linalg.norm(d - o * matrix[:, 0], axis=1) + 2 * delay_m) / C for o in offsets]

    def gain(d, tx):  # of the antenna, for directions in the radar's own frame
        return (1 - (d[:, 0] / tx) ** 2) * core.beam(np.arcsin(d[:, 2] / tx) + np.radians(DOWN))

    def work(m):
        (d, tx, first), (_, _, last) = delays(path[0][m], turned[0][m]), delays(path[2][m], turned[2][m])
        amp = 6000 * points[:, 3] * (1 - (d[:, 0] / tx) ** 2) / tx ** 2 * gain(d @ turned[0][m], tx) / gain(d, tx)
        out = np.empty((NUM_RX, p.samples), complex)
        for k in range(NUM_RX):
            tau, change = first[k], (last[k] - first[k]) / p.samples  # delay at the first sample, and per sample
            out[k] = tones(p.slope * tau / p.sample_rate + p.first_sample_hz * change,
                           amp * np.exp(2j * np.pi * (p.first_sample_hz * tau - 0.5 * p.slope * tau ** 2) + 1j * rx_phase[k]))
        r = np.random.default_rng(seeds[m]).normal(0, noise, (2, *out.shape))
        real, imag = np.round(out.real + r[0]), np.round(out.imag + r[1])  # whole numbers, as the converter gives
        echo[m] = np.clip(real, -32768, 32767) + 1j * np.clip(imag, -32768, 32767)

    with ThreadPoolExecutor(WORKERS) as ex:
        for done, _ in enumerate(ex.map(work, range(frames))):
            if done % 100 == 0:
                progress(done / frames)
    return Walk(p, echo, start + chirp / 2, path[1], turned[1], targets, delay_m)


def check_track(drift: float, jitter: float) -> None:
    if not (0 <= drift <= 0.2 and 0 <= jitter <= 0.02):
        raise ValueError("slow drift must be 0 to 200 mm, and quick errors 0 to 20 mm")


def track(walk: Walk, drift: float, jitter: float, seed: int = 1) -> np.ndarray:
    """The path as a tracker would report it, with these RMS errors (m) in each direction."""
    check_track(drift, jitter)
    rng, rate = np.random.default_rng([seed, 9]), 1 / np.median(np.diff(walk.time))
    return walk.path + drift * smooth_noise(len(walk.time), DRIFT_S * rate, rng) + jitter * smooth_noise(len(walk.time), JITTER_S * rate, rng)


def carry(walk: Walk, path: np.ndarray, angle: float = 0.0, distance: float = 0.1, mounting: float = 0.0, seed: int = 1, use: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Where the radar was, and which way its receivers pointed, from what the tracker reports.

    path      from track(): the tracker's position errors are already in it
    angle     RMS error of the reported angles (degrees); it changes as fast as the quick position errors, the worst case for focus
    distance  from the tracker down to the radar (m)
    mounting  RMS error in measuring that offset, in each direction (m)
    use       False ignores the turning, as if the radar always pointed straight
    """
    if not (0 <= angle <= 5 and 0 <= distance <= 1 and 0 <= mounting <= 0.05):
        raise ValueError("the angle error must be 0 to 5 degrees, the distance to the tracker 0 to 1000 mm and the mounting error 0 to 50 mm")
    rng, rate = np.random.default_rng([seed, 13]), 1 / np.median(np.diff(walk.time))
    wrong = rotations(angle * smooth_noise(len(walk.time), JITTER_S * rate, rng))
    seen = walk.turned @ wrong if use else np.broadcast_to(np.eye(3), walk.turned.shape)
    offset = np.array([0, 0, -distance])
    return path + (seen - walk.turned) @ offset + seen @ (mounting * rng.normal(size=3)), seen[:, :, 0]


def pieces(path: np.ndarray) -> list[slice]:
    """Overlapping stretches of the walk, PIECE long and half that apart."""
    x = np.maximum.accumulate(path[:, 0])
    starts = np.arange(x[0], x[-1] - PIECE + 1e-6, PIECE / 2)
    return [slice(int(np.searchsorted(x, a)), int(np.searchsorted(x, a + PIECE))) for a in starts]


def make_map(walk: Walk, path: np.ndarray, focus: bool = True, progress=lambda f, t: None, axis: np.ndarray | None = None) -> dict:
    """Image every piece of the walk with the reported path, and join them.

    Returns points (x, y, strength in dB, views, spread in m, seen: what each piece measured), the pieces' images with
    their middles and times, and how many pieces were focused. draw() makes one picture of them.
    """
    p, parts = walk.profile, pieces(path)
    reach = AREA[0] * np.tan(np.radians(VIEW)) - PIECE / 2
    seen, images, focused = [], [], 0
    for i, part in enumerate(parts):
        at = path[part]
        middle = (at[0] + at[-1]) / 2
        scan = Scan(p, walk.echo[part], at[:, 0] - middle[0], at[:, 1], np.ones(len(at), bool), walk.delay_m, lift=at[:, 2], axis=None if axis is None else axis[part])
        gx, gy, _ = core.make_grid(scan, -reach, reach, *AREA, limit=45_000)
        out = core.form_image(scan, gx, gy, focus)
        focused += out["focused"]
        # Echoes fall with the square of the distance; undo that so near and far compare
        level = np.abs(out["image"]) / core.aperture_weights(scan).sum() * (gy[:, None] ** 2 + CARRY ** 2)
        near = 1.6 * core.cross_resolution(p, scan.aperture, AREA[1]), 1.6 * p.resolution(C)
        for t in core.refine(scan, out, core.find_targets(level, gx, gy, *near), gx, gy, *near):
            if AREA[0] <= t["r"] <= AREA[1] and abs(t["x"]) <= reach:
                seen.append((t["x"] + middle[0], t["r"], level.max() * 10 ** (t["db"] / 20), i))
        images.append({"power": (level ** 2).astype(np.float32), "x": gx, "y": gy, "middle": float(middle[0]), "time": float(walk.time[part].mean())})
        many = sum(q[3] == i for q in seen)
        progress((i + 1) / len(parts), f"Piece {i + 1} of {len(parts)}: {many} bright point{'' if many == 1 else 's'}" + (f", autofocus {out['after'] / out['before']:.1f} times sharper" if out["focused"] else ""))
    return {"points": join(seen), "images": images, "pieces": len(parts), "focused": focused, "span": (float(path[0, 0]), float(path[-1, 0]))}


def draw(made: dict, errors: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """One picture from all pieces: power, xs and ys. errors come from correct() and put each piece where it belongs."""
    from scipy.ndimage import map_coordinates
    xs, ys = np.arange(*made["span"], 0.01), np.linspace(*AREA, int((AREA[1] - AREA[0]) / 0.02) + 1)
    total, weight = np.zeros((len(ys), len(xs))), np.zeros((len(ys), len(xs)))
    for i, im in enumerate(made["images"]):
        gx, gy = np.meshgrid(xs, ys)
        if errors is not None:
            at = _shift(gx.ravel() - im["middle"], gy.ravel()) @ errors[i]
            gx, gy = gx + at[0::2].reshape(gx.shape), gy + at[1::2].reshape(gy.shape)
        col = (gx - im["middle"] - im["x"][0]) / (im["x"][1] - im["x"][0])
        row = (gy - im["y"][0]) / (im["y"][1] - im["y"][0])
        inside = (col >= 0) & (col <= len(im["x"]) - 1)
        total += np.where(inside, map_coordinates(im["power"], [row, col], order=1, mode="nearest"), 0)
        weight += inside
    return total / np.maximum(weight, 1), xs, ys


def join(seen: list[tuple], reach: float = 0.12, depth_db: float = 20.0) -> list[dict]:
    """One point for each target from the pieces that saw it. A target must show up in at least two pieces."""
    points, left = [], sorted(seen, key=lambda q: -q[2])
    top = left[0][2] if left else 1.0
    while left:
        x, y, size, _ = left[0]
        group, others = {}, []
        for q in left:
            if np.hypot(q[0] - x, q[1] - y) < reach:
                group.setdefault(q[3], q)  # the strongest in each piece
            else:
                others.append(q)
        left = others
        if len(group) < 2 or size < top * 10 ** (-depth_db / 20):
            continue
        at = np.array([q[:2] for q in group.values()])
        points.append({"x": float(at[:, 0].mean()), "y": float(at[:, 1].mean()), "strength": float(20 * np.log10(size / top)), "views": len(group),
                       "spread": float(np.sqrt(np.sum(at.var(axis=0)))), "seen": [(k, q[0], q[1]) for k, q in group.items()]})
    return points


# ---- surveyed reflectors ----

def survey(targets: list[dict], count: int, error: float, seed: int = 1) -> list[dict]:
    """Pick `count` reflectors, evenly along the walk, and give their positions as a survey would, with this RMS error (m)."""
    if count == 0:
        return []
    if len(targets) < 4:
        raise ValueError("this walk passes too few reflectors to survey any. Walk at least 3.2 m, or survey 0")
    if not 2 <= count <= len(targets) - 2:
        raise ValueError(f"this walk passes {len(targets)} reflectors. Survey 0, or 2 to {len(targets) - 2} of them, so that at least 2 are left to check the result")
    if not 0 <= error <= 0.1:
        raise ValueError("the survey error must be 0 to 100 mm")
    rng, order = np.random.default_rng([seed, 11]), sorted(targets, key=lambda t: t["x"])
    return [{"name": t["name"], "x": t["x"] + error * rng.normal(), "y": t["y"] + error * rng.normal()} for t in (order[i] for i in np.linspace(0, len(order) - 1, count).round().astype(int))]


def _shift(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """How far a point is misplaced, per unit of a piece's path error. Rows: along and outward for each point in turn.

    x is measured from the middle of the piece. The columns are the path's error along, outward and up in the middle of
    the piece, then how fast each of these changes per meter walked. Both follow from keeping the measured distance, and
    its change along the piece, the same for the true path and the reported one.
    """
    one, zero, h = np.ones(len(x)), np.zeros(len(x)), CARRY
    along = np.array([one, zero, zero, -x, -y, h * one])
    outward = np.array([zero, one, -h / y, x * x / y, x, -h * x / y])
    return np.stack([along.T, outward.T], axis=1).reshape(-1, 6)


def _expected(times: np.ndarray, speed: float, drift: float, jitter: float) -> np.ndarray:
    """Covariance of the path errors of all pieces, from the tracker's stated errors. Drift is taken to last about DRIFT_S seconds."""
    apart, w2 = times[:, None] - times, 2 * DRIFT_S ** 2
    same = drift ** 2 * np.exp(-apart ** 2 / (2 * w2))
    slope = same * apart / w2 / speed  # error in one piece with the slope in another
    slopes = same * (1 / w2 - (apart / w2) ** 2) / speed ** 2
    n, eye = len(times), np.eye(len(times))
    # Quick errors last about 0.18 s, so a piece averages a few of them
    few = max(1.0, PIECE / speed / (2 * np.sqrt(np.pi) * JITTER_S))
    own, own_slope = jitter ** 2 / few, 12 * jitter ** 2 / few / PIECE ** 2
    cov = np.zeros((6 * n, 6 * n))
    for k in range(3):
        a, b = np.arange(n) * 6 + k, np.arange(n) * 6 + 3 + k
        cov[np.ix_(a, a)] = same + (own + 1e-10) * eye
        cov[np.ix_(b, b)] = slopes + (own_slope + 1e-10) * eye
        cov[np.ix_(a, b)] = slope
        cov[np.ix_(b, a)] = slope.T
    return cov


def correct(made: dict, known: list[dict], drift: float, jitter: float, known_error: float, speed: float) -> dict:
    """Use surveyed reflectors to take the tracker's errors out of the map.

    All pieces and all points are solved together: a point seen in several pieces must land in one place, and the
    surveyed ones where the survey put them. Errors in between are filled in from the tracker's stated errors.
    Returns points as before with error (expected, m) and surveyed (its name or None), the errors of each piece, and warnings.
    """
    points, images, warnings, n = made["points"], made["images"], [], len(made["images"])
    free = list(range(len(points)))
    names = {}
    for q in known:
        near = min(free, key=lambda i: np.hypot(points[i]["x"] - q["x"], points[i]["y"] - q["y"]), default=None)
        if near is None or np.hypot(points[near]["x"] - q["x"], points[near]["y"] - q["y"]) > max(0.15, min(0.35, 5 * drift)):
            warnings.append(f"{q['name']} was surveyed, but the radar did not find it near that place.")
        else:
            names[near] = q
            free.remove(near)
    if len(names) < 2:
        return {"points": [{**p, "error": None, "surveyed": None} for p in points], "errors": None, "warnings": [*warnings, "Fewer than two surveyed reflectors were found, so the map was not corrected."]}
    size, rows, right, weight = 6 * n + 2 * len(points), [], [], []
    for j, p in enumerate(points):
        for i, x, y in p["seen"]:
            block = np.zeros((2, size))
            block[:, 6 * i:6 * i + 6] = _shift(np.array([x - images[i]["middle"]]), np.array([y]))
            block[[0, 1], [6 * n + 2 * j, 6 * n + 2 * j + 1]] = 1
            rows.append(block)
            right += [x, y]
            weight += [1 / (0.001 + 2 * jitter + 0.05 * drift), 1 / (0.001 + jitter + 0.02 * drift)]  # left after _shift(), from simulated walks
    many = len(right)
    prior = np.zeros((size, size))
    prior[:6 * n, :6 * n] = np.linalg.inv(_expected(np.array([im["time"] for im in images]), speed, max(drift, 0.0005), jitter))
    placed = max(known_error, 0.0005)

    def solve(using):
        fixed = np.zeros((2 * len(using), size))
        for k, j in enumerate(using):
            fixed[[2 * k, 2 * k + 1], [6 * n + 2 * j, 6 * n + 2 * j + 1]] = 1
        a = np.vstack([*rows, fixed])
        b = np.array(right + [names[j][c] for j in using for c in ("x", "y")])
        w = np.array(weight + [1 / placed] * (2 * len(using)))
        trust = w ** 2
        for _ in range(10):  # a measurement far from the rest gets less say; the survey keeps its full weight
            cov = np.linalg.inv((a * trust[:, None]).T @ a + prior)
            best = cov @ (a.T @ (b * trust))
            trust[:many] = w[:many] ** 2 / (1 + ((b - a @ best)[:many] * w[:many] / 2.5) ** 2)
        return best, cov

    best, cov = solve(list(names))
    worst = (4.0, None)
    for j, q in names.items() if len(names) > 2 else ():  # does each one agree with what the others say?
        other, spread = solve([i for i in names if i != j])
        k = 6 * n + 2 * j
        off = np.hypot(other[k] - q["x"], other[k + 1] - q["y"])
        sigmas = off / np.sqrt(spread[k, k] + spread[k + 1, k + 1] + 2 * placed ** 2)
        if off > 0.02 and sigmas > worst[0]:
            worst = sigmas, f"{q['name']} does not fit the other surveyed reflectors: it is off by {off * 1000:.0f} mm. Check the survey."
    if worst[1]:
        warnings.append(worst[1])
    out = []
    for j, p in enumerate(points):
        k = 6 * n + 2 * j
        out.append({**p, "x": float(best[k]), "y": float(best[k + 1]), "error": float(np.sqrt(cov[k, k] + cov[k + 1, k + 1])), "surveyed": names[j]["name"] if j in names else None})
    return {"points": out, "errors": best[:6 * n].reshape(n, 6), "warnings": warnings}


def score(points: list[dict], targets: list[dict], span: tuple[float, float], leave_out: set[str] = frozenset()) -> dict:
    """Compare the map's points with the true reflectors that the walk passed. Surveyed ones in leave_out are not counted."""
    used = [t for t in targets if t["name"] in leave_out]
    points = [q for q in points if all(np.hypot(q["x"] - t["x"], q["y"] - t["y"]) > REACH for t in used)]
    targets = [t for t in targets if t["name"] not in leave_out]
    out = core.compare([{"x": q["x"], "r": q["y"]} for q in points], [t for t in targets if span[0] <= t["x"] <= span[1]], REACH)
    return {**out, "extra": len(points) - out["matched"]}
