"""Local web server for the suite. It only listens on this computer."""

from __future__ import annotations

import base64
import csv
import dataclasses
import io
import json
import os
import re
import tempfile
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np
from radar_range import DEFAULT_PROFILE, find_peak, read_profile

from . import core, height, simulate, walk
from .log import TITLES, Log, Progress, results

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
STATIC = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"), "/style.css": ("style.css", "text/css")}
FLOOR_DB = 70.0
SCENE_FOLDER = os.path.join(os.path.dirname(HERE), "simulations", "realistic_environments")
SCENE_FILES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".csv": "text/csv", ".jpg": "image/jpeg"}
SCENE_NAMES = {"forest": "Forest", "park": "Park", "city": "City", "office": "Office and warehouse"}
SURFACES = os.path.join(DATA, "surfaces.json")


def number(q: dict, key: str, default: float | None = None) -> float:
    value, name = q.get(key, default), key.replace("_", " ")
    if value in (None, ""):
        raise ValueError(f"{name} is missing")
    try:
        value = float(value)
    except OverflowError:
        value = 1e300
    except (TypeError, ValueError):
        value = np.nan
    if np.isnan(value):
        raise ValueError(f"{name} is not a number")
    if abs(value) > 1e9:
        raise ValueError(f"{name} is far too large")
    return value


def is_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and abs(value) < 1e9


def above_zero(q: dict, key: str, default: float | None) -> float:
    value = number(q, key, default)
    if value <= 0:
        raise ValueError(f"{key.replace('_', ' ')} must be more than zero")
    return value


def grid(value, columns: int | None, what: str) -> np.ndarray:
    """A list of rows from a request as an array, or a plain message if it is anything else."""
    try:
        a = np.array(value, float)
    except (TypeError, ValueError, OverflowError):
        a = np.array(np.nan)
    if a.size == 0 and a.ndim and columns is not None:
        return np.empty((0, columns))
    if a.ndim != 2 or columns not in (None, a.shape[1]) or not (np.abs(a) < 1e5).all():
        raise ValueError(f"the scene's {what} cannot be read")
    return a


def read_view(view, passes: int) -> tuple[np.ndarray, list[dict], np.ndarray, list[list[dict]]]:
    """Check what a scene sent: fixed points, known targets, outline, and the moving objects of each pass."""
    if not isinstance(view, dict):
        raise ValueError("the scene sent nothing that can be read")
    points = grid(view.get("points") or [], 4, "points")
    if not 1 <= len(points) <= 300_000:
        raise ValueError("the radar sees nothing from there. Turn or move the slider")
    rows = view.get("targets") or []
    if not isinstance(rows, list) or not all(isinstance(t, dict) for t in rows):
        raise ValueError("the scene's targets cannot be read")
    values = grid([[t.get(k) for k in ("x", "y", "z", "amplitude")] for t in rows], 4, "targets")
    targets = [dict(zip(("x", "y", "z", "amplitude"), v), name=str(t.get("name"))) for t, v in zip(rows, values.tolist())]
    outline = grid(view.get("outline") or [], 3, "outline")
    parts = view.get("passes") or []
    if not isinstance(parts, list) or not all(isinstance(part, dict) and isinstance(part.get("movers", []), list) for part in parts):
        raise ValueError("the scene's passes cannot be read")
    if len(parts) != passes:
        raise ValueError("the scene and the scan have different numbers of passes")
    movers = []
    for part in parts:
        movers.append([])
        for m in part.get("movers", []):
            if not isinstance(m, dict):
                raise ValueError("the scene's moving objects cannot be read")
            clean = {k: grid(m.get(k), n, "moving objects") for k, n in (("pose", 4), ("points", 3), ("amplitude", None))}
            clean.update({k: above_zero(m, k, None) for k in ("step_s", "look_s")})
            if len(clean["pose"]) < 2 or clean["amplitude"].shape[1] != len(clean["points"]):
                raise ValueError("the scene's moving objects cannot be read")
            movers[-1].append(clean)
    return points, targets, outline, movers


def pack(db: np.ndarray) -> dict:
    """An image as bytes: 255 is the brightest, 0 is FLOOR_DB below it."""
    level = np.clip((db - db.max()) / FLOOR_DB + 1, 0, 1) * 255
    return {"rows": db.shape[0], "cols": db.shape[1], "floor": FLOOR_DB, "data": base64.b64encode(level.astype(np.uint8).tobytes()).decode()}


def decibel(power: np.ndarray) -> np.ndarray:
    return 10 * np.log10(power + 1e-20)


def table(text: str, needed: list[str], optional: list[str] = ()) -> list[dict]:
    """Read CSV text with a header; the listed columns must hold numbers, except 'name' and 'file'."""
    rows = list(csv.DictReader(io.StringIO(text.lstrip("\ufeff").strip())))
    if not rows:
        raise ValueError("the table has no rows")
    out = []
    for i, row in enumerate(rows, 2):
        row = {(k or "").strip().lower(): (v or "").strip() if isinstance(v, str) else "" for k, v in row.items()}
        item = {}
        for k in [*needed, *optional]:
            if k in needed and not row.get(k):
                raise ValueError(f"line {i} has no value for {k}")
            try:
                item[k] = row[k] if k in ("name", "file") else float(row.get(k) or 0)
            except ValueError:
                raise ValueError(f"line {i}: {k} is not a number") from None
            if k not in ("name", "file") and not np.isfinite(item[k]):
                raise ValueError(f"line {i}: {k} is not a number")
        out.append(item)
    return out


class Suite:
    """The recording being worked on, and what has been computed from it."""

    def __init__(self):
        self.lock = threading.Lock()
        self.log = Log()
        self.progress = Progress(self.log)
        self.scan = self.name = self.truth = self.result = self.cloud_made = self.walked = None
        self.made = 0  # counts images, so that Compare cannot use one from another window

    def report(self, text):
        return lambda part, label=None: self.progress.update(part=float(part), text=label or text)

    def status(self, q):
        os.makedirs(DATA, exist_ok=True)
        files, groups = [], {}
        for n in sorted(os.listdir(DATA)):
            if n.endswith(".bin"):
                try:
                    size = os.path.getsize(os.path.join(DATA, n))
                except OSError:  # deleted meanwhile, or a link to nowhere
                    continue
                info = self.describe(os.path.join(DATA, n))
                files.append({"name": n, "megabytes": round(size / 1e6, 1), "simulated": bool(info)})
                if info and isinstance(info.get("group"), str) and is_number(info.get("height_m")):
                    groups.setdefault(info["group"], []).append([n, info["height_m"]])
        groups = [{"name": k, "passes": v} for k, v in reversed(groups.items()) if len(v) > 1]
        return {"files": files, "groups": groups, "folder": DATA, "scenes": simulate.SCENES, "places": SCENE_NAMES if os.path.isdir(SCENE_FOLDER) else {}, "scan": self.summary()}

    def summary(self):
        s = self.scan
        if s is None:
            return None
        return {"name": self.name, "simulated": bool(self.truth), "frames": len(s.x), "lost": int((~s.good).sum()), "length": s.aperture,
                "step": s.aperture / (len(s.x) - 1), "delay_mm": s.delay_m * 1000, "truth": self.truth, "max_range": 0.95 * s.profile.max_range(core.C),
                "range_resolution": core.RANGE_WIDTH * s.profile.resolution(core.C), "clipped": self.clipped(s)}

    @staticmethod
    def clipped(s):
        """Share of frames that reach the converter's limits, which adds false echoes."""
        top = np.maximum(np.abs(s.echo.real).max(axis=(1, 2)), np.abs(s.echo.imag).max(axis=(1, 2)))
        return float((top > 32000).mean())

    @staticmethod
    def describe(path):
        """What is known about a simulated recording, or None for any other."""
        try:
            with open(path, "rb") as f:
                marked = f.read(core.MARK.nbytes) == core.MARK.tobytes()
        except OSError:
            return None
        try:
            with open(path[:-4] + ".json", encoding="utf-8") as f:
                info = json.load(f)
            if (info["simulated"] and is_number(info["step_m"]) and info["step_m"] > 0 and is_number(info["chirps"]) and 1 <= info["chirps"] <= 255
                    and all("name" in t and all(is_number(t[k]) for k in "xyz") for t in info["targets"])):
                try:
                    info["outline"] = grid(info.get("outline") or [], 3, "outline").tolist()
                except ValueError:
                    info["outline"] = []
                return info
        except (OSError, ValueError, KeyError, TypeError, RecursionError):
            pass
        return {"simulated": True, "targets": []} if marked else None

    @staticmethod
    def profile(chirps):
        chirps = int(chirps)
        if not 1 <= chirps <= 255:
            raise ValueError("chirps per frame must be 1 to 255")
        return dataclasses.replace(read_profile(DEFAULT_PROFILE), chirps=chirps)

    def plan(self, q):
        return core.plan(self.profile(number(q, "chirps")), number(q, "length_m"), number(q, "speed_mm_s") / 1000, number(q, "frame_ms") / 1000, number(q, "distance_m"), number(q, "angle_deg"))

    def script(self, q):
        """The bench profile with this scan's frame settings filled in."""
        p = self.plan(q)
        if p["problems"]:
            raise ValueError("fix the scan's problems first")
        with open(DEFAULT_PROFILE, encoding="utf-8") as f:
            text = f.read()
        text = re.sub(r"100 ft bench test\n-- Purpose: .*", "slider SAR scan\n-- Purpose: made by the Radar SAR Suite. Start the slider so it moves at a constant\n"
                      f"--          {number(q, 'speed_mm_s'):g} mm/s before \"ok  StartFrame\" appears, and keep moving {p['seconds']:.0f} s.", text)
        text = re.sub(r"-- Then read the capture with .*\n-- profile values from this file\..*", "-- Then load the recording in the suite's Capture screen.", text)
        text = re.sub(r"-- Capture: .*", f"-- Capture: {p['frames']} frames in {p['seconds']:.0f} s, about {p['bytes'] / 1e6:.0f} MB", text)
        text = text.replace("bench_50ft.bin", "slider_scan.bin").replace("Finished. Now read", "Finished. Now load").replace(" with radar_range.py\"", " in the Radar SAR Suite\"")
        for key, value in {"FRAMES": p["frames"], "CHIRPS": int(number(q, "chirps")), "FRAME_MS": number(q, "frame_ms")}.items():
            text, n = re.subn(rf"^{key} = [\d.]+", f"{key} = {value:g}" if key == "FRAME_MS" else f"{key} = {value}", text, flags=re.M)
            assert n == 1, key
        return {"text": text}

    def simulate(self, q):
        os.makedirs(DATA, exist_ok=True)
        scene, motion, seed = str(q.get("scene")), number(q, "motion_mm", 0), int(number(q, "seed", 1))
        length, step = number(q, "length_m"), number(q, "step_mm") / 1000
        if length / max(step, 1e-9) > 5000:
            raise ValueError("a simulated scan can have at most 5,000 frames")
        name = f"simulated_{re.sub('[^a-z]', '', scene)}_{length:g}m_{step * 1000:g}mm_wobble{motion:g}mm_{seed}.bin"
        path = os.path.join(DATA, name)
        simulate.simulate(path, self.profile(4), scene, length, step, motion_mm=motion, seed=seed, progress=self.report("Simulating the radar signal"))
        return self.load({"path": name})

    def open(self, q):
        """Read one recording. Returns the scan, its file name and what is known about it."""
        path = os.path.expanduser(str(q.get("path") or "").strip())
        path = path if os.path.isabs(path) else os.path.join(DATA, path)
        if not path.endswith(".bin") or not os.path.isfile(path):
            raise ValueError("choose a .bin recording that exists on this computer")
        info = self.describe(path)
        p = self.profile(info["chirps"] if info and "chirps" in info else number(q, "chirps", 4))
        frames = whole = len(core.open_capture(path, p))
        y = None
        if info and "step_m" in info:
            if isinstance(info.get("frames"), int) and frames < info["frames"] <= 1_000_000:
                whole = info["frames"]  # the end of the file is missing; the start is still where it was
            x = core.even_track(whole, info["step_m"])[:frames]
        elif str(q.get("track") or "").strip():
            rows = table(q["track"], ["x_m"], ["y_m"])
            x, y = np.array([r["x_m"] for r in rows]), np.array([r["y_m"] for r in rows])
        else:
            x = core.even_track(frames, number(q, "speed_mm_s") * number(q, "frame_ms") / 1e6)
        if np.ptp(x) <= 0:
            raise ValueError("the slider positions are all the same")
        scan = core.load_scan(path, p, x, y, self.report("Reading the recording"), swap_iq=bool(q.get("swap_iq")))
        scan.rx_sign = -1 if q.get("reversed") else 1
        if info:
            scan.info["simulated"] = True
        scan.info["planned_frames"] = whole
        return scan, os.path.basename(path), info

    def load(self, q):
        self.scan, self.name, self.truth = self.open(q)
        self.result = None
        return self.summary()

    def need_scan(self):
        if self.scan is None:
            raise ValueError("load or simulate a recording first")
        return self.scan

    def ranges(self, q):
        s = self.need_scan()
        far = min(number(q, "far_m", 10), 0.95 * s.profile.max_range(core.C))
        if far < 1:
            raise ValueError("show at least 1 m")
        self.report("Computing range lines")(0.2)
        lines = core.range_lines(s, far)
        power = (np.abs(lines) ** 2).sum(axis=0)
        axis = core.range_axis(s.profile)[:power.shape[1]]
        mean = power[s.good].mean(axis=0)
        many, wide = max(1, len(power) // 400), max(1, power.shape[1] // 500)
        rows, cols = len(power) // many, power.shape[1] // wide
        small = power[:rows * many, :cols * wide].reshape(rows, many, cols, wide).mean(axis=1).max(axis=2)
        clear = axis > 0.5
        warnings, planned = [], s.info.get("planned_frames", len(s.x))
        if len(s.x) < planned:
            warnings.append(f"The file holds only {len(s.x)} of {planned} frames, so the end of the scan is missing.")
        same = core.chirps_per_position(lines[:, :, clear])
        if same > 1:
            warnings.append(f"Every {same} neighboring frames look the same, so this recording probably has {same * s.profile.chirps} chirps per frame. Load it again with that number.")
        # Swapped signals show up at the far end, so look there whatever range is shown. A few frames are enough
        some = np.flatnonzero(s.good)[::max(1, int(s.good.sum()) // 64)]
        whole = core.range_lines(dataclasses.replace(s, echo=s.echo[some], x=s.x[some], y=s.y[some], good=s.good[some]), 0.95 * s.profile.max_range(core.C))
        line = decibel((np.abs(whole) ** 2).sum(axis=0).mean(axis=0))
        at = core.range_axis(s.profile)[:len(line)]
        half = at > 0.5 * s.profile.max_range(core.C)
        if line[half].max() > line[(at > 0.5) & ~half].max() + 6:
            warnings.append(f"The strongest echo is at {at[half][line[half].argmax()]:.1f} m. If nothing strong stands there, the I and Q signals may be swapped: load the recording again with \"I and Q are swapped\" ticked.")
        return {"warnings": warnings, "range": axis[clear].round(4).tolist(), "db": (decibel(mean) - decibel(mean[clear].max()))[clear].round(1).tolist(),
                "waterfall": pack(decibel(small[:, int(np.ceil(0.5 / (axis[1] * wide))):]).T), "r0": 0.5, "r1": float(axis[-1]), "x0": float(s.x[0]), "x1": float(s.x[-1])}

    def calibrate(self, q):
        """Find the constant delay from a reflector straight ahead of the slider's center."""
        s, true = self.need_scan(), number(q, "known_m")
        if q.get("clear"):
            s.delay_m = 0.0
            self.result = None
            return self.summary()
        if not 1 <= true <= 0.9 * s.profile.max_range(core.C):
            raise ValueError("the known distance must be at least 1 m and within the radar's range")
        middle = s.good & (np.abs(s.x) <= max(s.aperture * 0.025, 2 * np.abs(s.x).min() + 1e-6))
        if not middle.any():
            raise ValueError("no good frames near the slider's center")
        expected = true - float(s.y[middle].mean())  # the antenna may have been off the slider's line there
        lines = core.range_lines(s, expected + 1.5)
        power = (np.abs(lines[:, middle]) ** 2).sum(axis=(0, 1))
        r, snr = find_peak(power, core.range_axis(s.profile)[:len(power)], expected - 0.3, expected + 0.3)
        if not snr >= 15:
            raise ValueError("no clear reflector within 30 cm of that distance. If the distance is right, look at the echoes out to the full range: "
                             "a strong one near the far end means that the I and Q signals are swapped")
        s.delay_m, self.result = float(r - expected), None
        return self.summary()

    @staticmethod
    def area(q):
        x, r = (number(q, "x0"), number(q, "x1")), (number(q, "r0"), number(q, "r1"))
        if min(x[1] - x[0], r[1] - r[0]) < 0.1:
            raise ValueError("the image area must be at least 10 cm wide and deep")
        return x, r

    def image(self, q):
        s, (x, r), depth = self.need_scan(), self.area(q), above_zero(q, "depth_db", 25)
        xs, rs, coarse = core.make_grid(s, *x, *r)
        out = core.form_image(s, xs, rs, bool(q.get("focus")), self.report("Forming the image"))
        cross = core.cross_resolution(s.profile, s.aperture, float(rs.mean()))
        warnings = list(out["warnings"])
        self.report("Locating targets")(0.98)
        near = 1.6 * cross, 1.6 * s.profile.resolution(core.C)
        found = core.refine(s, out, core.find_targets(out["image"], xs, rs, *near, depth), xs, rs, *near)
        same, other = core.receiver_agreement(s, out, found[:12])
        if other > same + 0.15:
            warnings.append(f"The receivers agree better in the opposite order ({other:.0%} against {same:.0%}). The board may be turned around, or the slider moved the other way: "
                            "load the recording again with \"Receivers run the other way\" changed.")
        if self.clipped(s) > 0.01:
            warnings.append("The echoes reach the converter's limit in some frames, which adds false targets. Lower the receiver gain or move the slider back.")
        self.made += 1
        self.result = {"found": found, "id": self.made, "power": np.abs(out["image"]) ** 2, "xs": xs, "rs": rs}
        motion = out["phase"] * core.wavelength(s.profile) / (4 * np.pi) * 1000
        every = max(1, len(motion) // 500)
        return {"id": self.made, "warnings": warnings, "outline": self.outline(xs, rs), "image": pack(decibel(np.abs(out["image"]) ** 2)), "x0": xs[0], "x1": xs[-1], "r0": rs[0], "r1": rs[-1], "coarse": coarse, "targets": found,
                "focused": out["focused"], "gain": out["after"] / out["before"], "motion": {"x": s.x[::every].tolist(), "mm": motion[::every].round(3).tolist()},
                "motion_rms": float(motion.std()), "cross": core.CROSS_WIDTH * cross, "cross_at": float(rs.mean()), "range": core.RANGE_WIDTH * s.profile.resolution(core.C), "scan": self.summary()}

    def outline(self, xs, rs):
        """True surfaces of a scanned scene inside the image, as x and distance."""
        p = np.array((self.truth or {}).get("outline") or np.empty((0, 3)), float).reshape(-1, 3)
        r = np.hypot(p[:, 1], p[:, 2])
        inside = (p[:, 0] >= xs[0]) & (p[:, 0] <= xs[-1]) & (r >= rs[0]) & (r <= rs[-1])
        return np.column_stack([p[inside, 0], r[inside]]).round(3).tolist()

    def need_image(self, q):
        if self.result is None:
            raise ValueError("form an image first")
        if q.get("id") is not None and int(number(q, "id")) != self.result["id"]:
            raise ValueError("another window has formed a different image since. Form the image again here")
        return self.result

    def reflectivity(self, q):
        """How strongly a surface in the image reflects, measured against a corner reflector of known size."""
        im, edge = self.need_image(q), number(q, "edge_cm") / 100
        if not 0.01 <= edge <= 1:
            raise ValueError("the reflector's edge must be 1 to 100 cm")
        size = 4 * np.pi * edge ** 4 / (3 * core.wavelength(self.scan.profile) ** 2)
        out = core.reflectivity(im["power"], im["xs"], im["rs"], tuple(number(q, k) for k in ("x0", "x1", "r0", "r1")), (number(q, "ref_x"), number(q, "ref_r")), size,
                                number(q, "below_m"), number(q, "ref_below_m"))
        return {**out, "simulated": bool(self.truth)}

    def surfaces(self, q):
        """Read, or replace, the measured corrections that the scenes use (dB for each material)."""
        if "set" in q:
            if not isinstance(q["set"], dict):
                raise ValueError("the corrections must be a list of materials with one number each")
            clean = {str(k)[:20]: number(q["set"], k) for k in q["set"]}
            clean = {k: v for k, v in clean.items() if abs(v) <= 40}
            os.makedirs(DATA, exist_ok=True)
            # Written beside the old file first, so that a scene never reads half of it
            with tempfile.NamedTemporaryFile("w", dir=DATA, prefix="surfaces_", suffix=".part", delete=False, encoding="utf-8") as f:
                json.dump(clean, f, indent=1)
            os.replace(f.name, SURFACES)
        try:
            with open(SURFACES, encoding="utf-8") as f:
                saved = json.load(f)
            return {"adjust": {k: v for k, v in saved.items() if is_number(v)} if isinstance(saved, dict) else {}}
        except (OSError, ValueError, RecursionError):
            return {"adjust": {}}

    def scan_scene(self, q):
        """Turn what the radar sees in a 3D scene into one recording for each slider height, and load the first."""
        scene = str(q.get("scene"))
        if scene not in SCENE_NAMES:
            raise ValueError("unknown scene")
        length, step, speed, motion = number(q, "length_m"), number(q, "step_mm", 1) / 1000, number(q, "speed_mm_s", 20) / 1000, number(q, "motion_mm", 0)
        heights = q.get("heights") or [0]
        if not isinstance(heights, list):
            raise ValueError("the slider heights must be a list of numbers")
        heights = [number({"slider height": h}, "slider height") for h in heights]
        if not (1 <= len(heights) <= 8 and heights[0] == 0 and heights[-1] <= 3 and all(a < b for a, b in zip(heights, heights[1:]))):
            raise ValueError("use 1 to 8 different slider heights within 3 m, lowest first")
        if step <= 0 or speed <= 0 or length / step * len(heights) > 10_000:
            raise ValueError("a simulated scan can have at most 10,000 frames in all")
        points, known, surface, moving = read_view(q.get("view") or {}, len(heights))
        extra = np.array([[t[k] for k in ("x", "y", "z", "amplitude")] for t in known], float).reshape(-1, 4)
        os.makedirs(DATA, exist_ok=True)
        seed, names = int(number(q, "seed", 1)), []
        first = stem = f"simulated_{scene}_{time.strftime('%Y%m%d_%H%M%S')}"
        n = 1
        while any(f.startswith(stem + "_") for f in os.listdir(DATA)):
            n += 1
            stem = f"{first}r{n}"
        try:
            self.record_passes(names, stem, scene, q.get("place"), heights, np.vstack([points, extra]), known, surface, moving, length, step, speed, motion, seed)
        except BaseException:  # half a set of passes is of no use
            for name in names:
                for path in (os.path.join(DATA, name), os.path.join(DATA, name[:-4] + ".json")):
                    if os.path.exists(path):
                        os.remove(path)
            raise
        return {**self.load({"path": names[0]}), "names": names}

    def record_passes(self, names, stem, scene, place, heights, points, known, surface, moving, length, step, speed, motion, seed):
        """Write one simulated recording for each slider height; names lists the files as they are begun."""
        for k, h in enumerate(heights):
            names.append(f"{stem}_{k + 1}.bin")
            lift = np.array([0, 0, h, 0])
            movers = [{**m, "pose": m["pose"] - lift} for m in moving[k]]
            targets = [{"name": t["name"], "x": t["x"], "y": t["y"], "z": t["z"] - h} for t in known]
            outline = (surface - lift[:3]).round(3).tolist()
            label = f"Simulating pass {k + 1} of {len(heights)}" if len(heights) > 1 else "Simulating the radar signal"
            tell = lambda part, k=k, label=label: self.progress.update(part=(k + part) / len(heights), text=label)
            simulate.record(os.path.join(DATA, names[-1]), self.profile(4), points - lift, targets, length, step, motion_mm=motion, seed=seed + k, movers=movers,
                            frame_s=step / speed, progress=tell, info={"scene": SCENE_NAMES[scene], "place": place, "height_m": h, "group": stem, "outline": outline, "moving": len(movers)})

    def compare(self, q):
        self.need_image(q)
        survey = table(str(q.get("survey") or ""), ["name", "x_m", "y_m"], ["z_m"])
        points = [{"name": r["name"], "x": r["x_m"], "y": r["y_m"], "z": r["z_m"]} for r in survey]
        return {**core.compare(self.result["found"], points, above_zero(q, "reach_cm", 25) / 100), "simulated": bool(self.truth)}

    def cloud(self, q):
        """3D points from recordings made at different slider heights."""
        rows = table(str(q.get("passes") or ""), ["file", "height_m"])
        if not 2 <= len(rows) <= 8:
            raise ValueError("list 2 to 8 passes, each with its file and height")
        x, r = self.area(q)
        z, depth = (number(q, "z0", -3), number(q, "z1", 5)), above_zero(q, "depth_db", 25)
        reference = None
        if str(q.get("reference") or "").strip():
            parts = str(q["reference"]).replace(",", " ").split()
            if len(parts) != 3:
                raise ValueError("the reference reflector needs three numbers: x, y and z")
            reference = tuple(number({"reference": v}, "reference") for v in parts)
        delay, passes, truth = self.scan.delay_m if self.scan else 0.0, [], []
        for i, row in enumerate(rows):
            self.report(f"Reading pass {i + 1} of {len(rows)}")(i / len(rows) / 10)
            scan, _, info = self.open({**q, "path": row["file"], "track": ""})
            scan.delay_m = delay
            scan.info.setdefault("simulated", False)
            passes.append((scan, row["height_m"]))
            truth.append(info)
        tell = lambda f, t: self.progress.update(part=0.1 + 0.9 * float(f), text=t)
        out = height.point_cloud(passes, x, r, z, focus=bool(q.get("focus")), depth_db=depth, progress=tell, reference=reference)
        self.cloud_made = out
        first = truth[0] or {}
        place = {"scene": first.get("scene"), "place": first["place"], "height_m": rows[0]["height_m"], "targets": first["targets"]} if first.get("place") else None
        return {**out, "place": place, "truth": self.score_cloud(out["points"], truth[0], rows[0]["height_m"], x, r)}

    @staticmethod
    def score_cloud(points, info, lift, x, r):
        """Errors at the known reflectors of a simulated scene, for those inside the area."""
        rows = []
        for t in (info or {}).get("targets", []):
            at = np.array([t["x"], t["y"], t["z"] + lift])
            if not (x[0] <= at[0] <= x[1] and r[0] <= np.hypot(at[1], t["z"]) <= r[1]):
                continue
            near = min(points, key=lambda p: np.hypot(np.hypot(p["x"] - at[0], p["y"] - at[1]), p["z"] - at[2]), default=None)
            off = None if near is None else np.array([near["x"], near["y"], near["z"]]) - at
            found = off is not None and float(np.linalg.norm(off)) <= 0.25
            rows.append({"name": t["name"], "x": at[0], "y": at[1], "z": at[2], "found": found, "error": [float(v) for v in off] if found else None})
        return rows

    def walk(self, q):
        """Simulate carrying the radar past a scene, and map it from an imperfectly tracked path."""
        setup = (number(q, "length_m", 5), number(q, "speed_m_s", 1.2), number(q, "frame_ms", 1) / 1000, number(q, "bob_mm", 20) / 1000)
        turn, angle, distance, mounting, use = number(q, "turn_deg", 0), number(q, "angle_deg", 0), number(q, "distance_mm", 100) / 1000, number(q, "mounting_mm", 0) / 1000, bool(q.get("use_angles", True))
        seed, drift, jitter = int(number(q, "seed", 1)), number(q, "drift_mm", 20) / 1000, number(q, "jitter_mm", 0.5) / 1000
        if seed < 0:
            raise ValueError("the random seed must be zero or more")
        walk.check_track(drift, jitter)
        surveyed, survey_error = int(number(q, "surveyed", 0)), number(q, "survey_mm", 2) / 1000
        key = (*setup, turn, seed)
        if self.walked is None or self.walked[0] != key:
            self.walked = None  # free the old one first
            self.walked = key, walk.simulate(self.profile(1), *setup, turn=turn, seed=seed, progress=lambda f: self.progress.update(part=0.25 * f, text="Simulating the walk"))
        made = self.walked[1]
        known = walk.survey(made.targets, surveyed, survey_error, seed)
        path, axis = walk.carry(made, walk.track(made, drift, jitter, seed), angle, distance, mounting, seed, use)
        out = walk.make_map(made, path, bool(q.get("focus")), lambda f, t: self.progress.update(part=0.25 + 0.75 * f, text=t), axis)
        # What turning adds to the errors that the correction should expect
        drift, jitter = float(np.hypot(drift, mounting)), float(np.hypot(jitter, np.radians(angle if use else turn) * distance))
        true, every, warnings = made.path, max(1, len(path) // 600), []
        span, names = (float(path[0, 0]) + walk.PIECE / 2, float(path[-1, 0]) - walk.PIECE / 2), {k["name"] for k in known}
        points, errors, before = out["points"], None, None
        if known:
            self.report("Correcting the map with the surveyed reflectors")(0.99)
            fixed = walk.correct(out, known, drift, jitter, survey_error, setup[1])
            before = walk.score(points, made.targets, span, names)["rmse"]
            points, errors = fixed["points"], fixed["errors"]
            warnings += fixed["warnings"]
        result = walk.score(points, made.targets, span, names)
        if q.get("focus") and jitter and out["focused"] < out["pieces"] / 2:
            warnings.append(f"Autofocus helped in only {out['focused']} of {out['pieces']} pieces of the walk.")
        power, xs, ys = walk.draw(out, errors)
        points = [{k: v for k, v in p.items() if k != "seen"} for p in points]
        return {"image": pack(decibel(power)), "x0": float(xs[0]), "x1": float(xs[-1]), "r0": float(ys[0]), "r1": float(ys[-1]), "points": points, "score": result, "known": known, "corrected": errors is not None, "before": before,
                "pieces": out["pieces"], "focused": out["focused"], "frames": len(path), "seconds": float(made.time[-1]), "warnings": warnings, "simulated": True,
                "path": {"x": true[::every, 0].tolist(), "side_mm": (true[::every, 1] * 1000).round(2).tolist(), "up_mm": ((true[::every, 2] - walk.CARRY) * 1000).round(2).tolist()}}

    def export(self, q):
        """The 3D points as the text of a CSV, PLY or DXF file."""
        if self.cloud_made is None:
            raise ValueError("compute the 3D points first")
        write = {"csv": height.write_csv, "ply": height.write_ply, "dxf": height.write_dxf}.get(str(q.get("format")))
        if not write:
            raise ValueError("choose CSV, PLY or DXF")
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "points")
            try:
                write(path, self.cloud_made)
            except ImportError:
                raise ValueError("DXF files need one more package: pip install ezdxf") from None
            with open(path, encoding="utf-8") as f:
                return {"text": f.read(), "name": ("simulated_" if self.cloud_made["simulated"] else "") + f"radar_points.{q['format']}"}


SUITE = Suite()
ACTIONS = ("status", "plan", "script", "simulate", "load", "ranges", "calibrate", "image", "compare", "scan_scene", "reflectivity", "surfaces", "cloud", "export", "walk")


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, body, kind="application/json"):
        body = body if isinstance(body, bytes) else json.dumps(body, default=float).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def local(self):
        """Refuse other websites that try to reach this server through the browser."""
        if (self.headers.get("Host") or "").rsplit(":", 1)[0] in ("127.0.0.1", "localhost"):
            return True
        self.reply(403, {"error": "this server only answers on localhost"})
        return False

    def do_GET(self):
        if not self.local():
            return
        path = urlparse(self.path).path
        if path == "/api/progress":
            self.reply(200, SUITE.progress)
        elif path == "/api/log":
            last = parse_qs(urlparse(self.path).query).get("after", ["0"])[0]
            self.reply(200, {"lines": SUITE.log.after(int(last) if last.isascii() and last.isdigit() else 0), "last": SUITE.log.next - 1})
        elif path in STATIC:
            name, kind = STATIC[path]
            with open(os.path.join(HERE, "web", name), "rb") as f:
                self.reply(200, f.read(), kind)
        elif re.fullmatch(r"/scenes/(previews/)?[a-z0-9_]+\.[a-z]+", path):
            kind = SCENE_FILES.get(os.path.splitext(path)[1])
            try:
                with open(os.path.join(SCENE_FOLDER, *path.split("/")[2:]), "rb") as f:
                    self.reply(200, f.read(), kind) if kind else self.reply(404, {"error": "not found"})
            except OSError:
                self.reply(404, {"error": "not found"})
        else:
            self.reply(404, {"error": "not found"})

    def do_POST(self):
        if not self.local():
            return
        action = urlparse(self.path).path.removeprefix("/api/")
        # A JSON content type cannot be sent across sites without permission, which is never given
        if action not in ACTIONS or not (self.headers.get("Content-Type") or "").startswith("application/json"):
            return self.reply(404, {"error": "not found"})
        try:
            size = int(self.headers.get("Content-Length") or 0)
            if size > 80_000_000:
                raise ValueError("the request is too large")
            try:
                q = json.loads(self.rfile.read(max(size, 0)) or b"{}")
            except RecursionError:
                raise ValueError("the request is not valid") from None
            if not isinstance(q, dict):
                raise ValueError("the request is not valid")
            if action in ("plan", "script", "surfaces"):
                return self.reply(200, getattr(SUITE, action)(q))
            with SUITE.lock:
                SUITE.progress.update(part=0.0, text="")
                self.reply(200, self.logged(action, q))
        except (BrokenPipeError, ConnectionResetError):
            pass  # the browser window was closed
        except MemoryError:
            self.reply(400, {"error": "not enough memory. Use a shorter scan or a smaller area"})
        except (ValueError, OSError) as e:
            self.reply(400, {"error": str(e) or "the request failed"})
        except Exception as e:  # a bug: say so instead of dropping the connection
            traceback.print_exc()
            self.reply(500, {"error": f"something went wrong inside the suite ({type(e).__name__}). Details are in the terminal"})

    @staticmethod
    def logged(action, q):
        """Do one action, and write its start, findings, warnings and end into the log."""
        if action not in TITLES:
            return getattr(SUITE, action)(q)
        log, begin = SUITE.log, time.monotonic()
        log.add("start", TITLES[action])
        try:
            out = getattr(SUITE, action)(q)
            for text in results(action, out):
                log.add("result", text)
            for text in out.get("warnings") or []:
                log.add("warning", text)
        except MemoryError:
            log.add("error", "Not enough memory")
            raise
        except Exception as e:
            text = str(e) if isinstance(e, (ValueError, OSError)) and str(e) else f"something went wrong ({type(e).__name__})"
            log.add("error", text[0].upper() + text[1:])
            raise
        log.add("done", f"{TITLES[action]} finished in {time.monotonic() - begin:.1f} s")
        return out

    def log_message(self, *args):
        pass


def serve(port: int = 8765, open_browser: bool = True) -> None:
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"Radar SAR Suite is running at {url}  (Ctrl+C to stop)", flush=True)
    if open_browser:
        threading.Timer(0.5, webbrowser.open, [url]).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
