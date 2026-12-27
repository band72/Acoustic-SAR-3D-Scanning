"""What the suite is doing and has found, line by line, for the Log screen. Kept in memory only."""

from __future__ import annotations

import threading
import time
from collections import deque

# Actions that appear in the log; the others only fill in the screens
TITLES = {"simulate": "Simulate a simple test", "load": "Load a recording", "ranges": "Range lines", "calibrate": "Calibrate the radar delay", "image": "Form image",
          "compare": "Compare with surveyed points", "scan_scene": "Scan the scene", "reflectivity": "Measure a surface", "cloud": "Find 3D points", "export": "Save 3D points", "walk": "Walk and map"}
MOST = 10  # points listed for one result


class Log:
    def __init__(self, size: int = 2000):
        self.lines, self.next, self.lock = deque(maxlen=size), 1, threading.Lock()

    def add(self, kind: str, text: str) -> None:
        """kind: start, step, result, warning, error or done."""
        with self.lock:
            self.lines.append({"id": self.next, "time": time.time(), "kind": kind, "text": text})
            self.next += 1

    def after(self, last: int) -> list[dict]:
        with self.lock:
            return [line for line in self.lines if line["id"] > last]


class Progress(dict):
    """The progress bar's state; every new text also goes into the log."""

    def __init__(self, log: Log):
        super().__init__(part=0.0, text="")
        self.log = log

    def update(self, *a, **k):
        new = k.get("text")
        if new and new != self["text"]:
            self.log.add("step", new)
        super().update(*a, **k)


def mm(v: float) -> str:
    return f"{v * 1000:.1f} mm"


def listed(rows: list, text) -> list[str]:
    return [text(i, q) for i, q in enumerate(rows[:MOST], 1)] + ([f"and {len(rows) - MOST} more"] if len(rows) > MOST else [])


def results(action: str, out: dict) -> list[str]:
    """The findings of one finished action in plain lines."""
    if action in ("simulate", "load", "scan_scene"):
        many = len(out.get("names", []))
        return [f"{out['name']}: {out['frames']} frames over {out['length']:.2f} m{', simulated' if out['simulated'] else ''}" + (f", first of {many} passes" if many > 1 else "")]
    if action == "calibrate":
        return [f"Subtracting {out['delay_mm']:.1f} mm from every distance" if out["delay_mm"] else "Calibration removed"]
    if action == "image":
        return [f"{len(out['targets'])} targets, " + (f"autofocus made the image {out['gain']:.1f} times sharper" if out["focused"] else "autofocus not used"),
                *listed(out["targets"], lambda i, t: f"Target {i}: x {t['x']:.4f} m, distance {t['r']:.4f} m, {t['db']:.1f} dB")]
    if action == "compare":
        return [f"Found {out['matched']} of {len(out['rows'])} points" + (f", typical error {mm(out['rmse'])}" if out["matched"] else "")]
    if action == "reflectivity":
        return [f"The surface measures {out['db']:.1f} dB, {out['incidence_deg']:.0f} degrees from straight down"]
    if action == "cloud":
        known = out.get("truth") or []
        return [f"{len(out['points'])} points found, {len(out['left_out'])} left out" + (f"; {sum(t['found'] for t in known)} of {len(known)} known reflectors matched" if known else ""),
                *listed(out["points"], lambda i, q: f"Point {i}: x {q['x']:.3f}, y {q['y']:.3f}, z {q['z']:.3f} m, height error about {mm(q['error_z'])}")]
    if action == "walk":
        s = out["score"]
        fixed = [f"{len(out['known'])} surveyed reflectors corrected the map: {mm(out['before'])} before, {mm(s['rmse'])} after"] if out["corrected"] and out["before"] and s["matched"] else []
        return [*fixed, f"Found {s['matched']} of {len(s['rows'])} {'other ' if out['known'] else ''}reflectors and {s['extra']} false points" + (f", typical error {mm(s['rmse'])}" if s["matched"] else ""),
                *listed(out["points"], lambda i, q: f"Point {i}: x {q['x']:.3f}, y {q['y']:.3f} m, seen in {q['views']} pieces" + (", surveyed" if q.get("surveyed") else ""))]
    if action == "export":
        return [f"Saved {out['name']}"]
    return []
