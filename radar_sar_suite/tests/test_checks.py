"""Warnings, setup errors, surface measurement and scene scans."""

import dataclasses
import json
import os
import subprocess
import shutil
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest
from radar_sar_suite import core, server, simulate

P = dataclasses.replace(server.read_profile(server.DEFAULT_PROFILE), chirps=1)
THREE = np.array([(-0.9, 3.0, -0.5, 1), (0, 4, -0.3, 1), (1.0, 4.6, -0.3, 1)], float)
CLUTTER = np.column_stack([np.random.default_rng(5).uniform(-2, 2, 25), np.random.default_rng(6).uniform(2, 6, 25), np.full(25, -1.0), np.full(25, 0.02)])


def made(tmp_path, points=THREE, frames=301, step=0.002, flip=False, **k):
    path = str(tmp_path / "r.bin")
    if flip:  # the same scene seen by a board turned around: mirror the scene, then the track
        points = points * [-1, 1, 1, 1]
    simulate.record(path, P, points, [], length=(frames - 1) * step, step=step, delay_mm=0, **k)
    s = core.load_scan(path, P, core.even_track(frames, step) * (-1 if flip else 1))
    return s


def image(s, focus=False, x=(-1.3, 1.3), r=(2.7, 5.0)):
    xs, rs, _ = core.make_grid(s, *x, *r)
    return core.form_image(s, xs, rs, focus), xs, rs


def test_autofocus_refuses_noise_and_already_sharp_images(tmp_path):
    out, *_ = image(made(tmp_path, np.array([[0, 4, 0, 1e-9]])), True)
    assert not out["focused"] and "no target" in out["warnings"][0]
    out, *_ = image(made(tmp_path), True)
    assert not out["focused"] and not out["phase"].any()


def test_fast_wobble_is_reported(tmp_path, monkeypatch):
    t = np.arange(301)
    for size, warned in ((0.0008, False), (0.0045, True)):
        monkeypatch.setattr(simulate, "motion_error", lambda n, rms, rng, size=size: size * np.sin(2 * np.pi * t / 34))
        out, *_ = image(made(tmp_path, np.vstack([THREE, CLUTTER])), True)
        assert out["focused"] and bool(out["warnings"]) == warned, (size, out["tried"])


def test_reversed_receivers_are_noticed(tmp_path):
    for flip in (False, True):
        s = made(tmp_path, flip=flip)
        out, xs, rs = image(s)
        found = core.find_targets(out["image"], xs, rs, 0.03, 0.08)
        same, other = core.receiver_agreement(s, out, found)
        assert (other > same + 0.15) == flip, (flip, same, other)
        if flip:
            s.rx_sign = -1
            out, xs, rs = image(s)
            assert core.receiver_agreement(s, out, core.find_targets(out["image"], xs, rs, 0.03, 0.08))[0] > 0.98


def test_strong_echoes_do_not_overflow():
    stack = np.full((4, 40, 40), 4e9 + 1e9j, np.complex64) * np.exp(1j * np.arange(4) * 0.3).astype(np.complex64)[:, None, None]
    assert np.allclose(core.align_receivers(stack), np.arange(4) * 0.3, atol=1e-4)


def test_distance_is_exact_between_bins(tmp_path):
    for r in (4.0, 4.0021, 4.0043):
        s = made(tmp_path, np.array([[0, r, 0, 1.0]]), noise=5)
        out, xs, rs = image(s, x=(-0.2, 0.2), r=(3.8, 4.2))
        t = core.refine(s, out, core.find_targets(out["image"], xs, rs, 0.03, 0.08), xs, rs)[0]
        assert abs(t["r"] - r) < 0.0003


def test_shown_widths_match_the_image(tmp_path):
    s = made(tmp_path, np.array([[0, 4, 0, 1.0]]), noise=5)
    out, *_ = image(s, x=(-0.1, 0.1), r=(3.8, 4.2))
    for axis, want in (("x", core.CROSS_WIDTH * core.cross_resolution(P, 0.6, 4)), ("r", core.RANGE_WIDTH * P.resolution(core.C))):
        v = np.linspace(-0.05, 0.05, 401)
        xs, rs = (v, np.array([4.0])) if axis == "x" else (np.array([0.0]), 4 + v)
        cut = np.abs(core.combine(core.backproject(s, out["lines"], xs, rs), out["rx_phase"])).ravel()
        assert np.ptp(v[cut > cut.max() / 2 ** 0.5]) == pytest.approx(want, rel=0.06)


def test_common_shift_is_separated():
    survey = [{"name": str(i), "x": x, "y": y, "z": 0} for i, (x, y) in enumerate([(-1, 3), (0, 4), (1, 5)])]
    found = [{"x": s["x"] + 0.010, "r": s["y"] - 0.004} for s in survey]
    c = core.compare(found, survey)
    assert c["shift_x"] == pytest.approx(0.010) and c["shift_r"] == pytest.approx(-0.004) and c["rmse_after_shift"] < 1e-9


def test_surface_reflectivity_is_recovered(tmp_path):
    """Level ground of -12 dB, 1 m below the slider, against a 10 cm corner reflector."""
    rng, n, below = np.random.default_rng(3), 40_000, 1.0
    x, y = rng.uniform(-1.4, 1.4, n), rng.uniform(2.6, 5.2, n)
    r = np.sqrt(x ** 2 + y ** 2 + below ** 2)
    amp = np.sqrt(10 ** -1.2 * 2.8 * 2.6 / n) * core.beam(np.arcsin(below / r))
    size = 4 * np.pi * 0.1 ** 4 / (3 * core.wavelength(P) ** 2)
    reflector = [0.6, 3.2, -0.5, np.sqrt(size) * core.beam(np.arcsin(0.5 / np.sqrt(0.36 + 3.2 ** 2 + 0.25)))]
    s = made(tmp_path, np.vstack([np.column_stack([x, y, np.full(n, -below), amp]), reflector]), noise=5)
    out, xs, rs = image(s, x=(-1, 1), r=(2.9, 4.8))
    got = core.reflectivity(np.abs(out["image"]) ** 2, xs, rs, (-0.6, 0.2, 3.6, 4.6), (0.6, np.hypot(3.2, 0.5)), size, below, 0.5)
    assert got["db"] == pytest.approx(-12, abs=1.0)


@pytest.fixture
def web(tmp_path, monkeypatch):
    monkeypatch.setattr(server, "DATA", str(tmp_path))
    monkeypatch.setattr(server, "SURFACES", str(tmp_path / "surfaces.json"))
    monkeypatch.setattr(server, "SUITE", server.Suite())
    host = server.ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
    threading.Thread(target=host.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{host.server_address[1]}"

    def call(action, body=None):
        q = urllib.request.Request(base + action, None if body is None else json.dumps(body).encode(), {"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(q, timeout=120) as a:
                data = a.read()
                return a.status, json.loads(data) if a.headers["Content-Type"].startswith("application/json") else data
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())
    yield call
    host.shutdown()


def test_simulated_files_stay_marked_and_errors_are_explained(web, tmp_path):
    ok, scan = web("/api/simulate", {"scene": "reflectors", "length_m": 0.3, "step_mm": 3})
    assert ok == 200
    shutil.copy(tmp_path / scan["name"], tmp_path / "copied.bin")
    (tmp_path / "broken.bin").write_bytes((tmp_path / scan["name"]).read_bytes())
    (tmp_path / "broken.json").write_text('{"simulated": true}')
    for name in ("copied.bin", "broken.bin"):
        code, got = web("/api/load", {"path": name, "chirps": 4, "speed_mm_s": 60, "frame_ms": 50})
        assert code == 200 and got["simulated"], got
    code, got = web("/api/image", {"x0": -30, "x1": 0, "r0": 39, "r1": 40.5})
    assert code == 400 and "far corner" in got["error"]
    code, a = web("/api/image", {"x0": -0.5, "x1": 0.5, "r0": 3.8, "r1": 4.3})
    assert code == 200
    web("/api/image", {"x0": -0.4, "x1": 0.5, "r0": 3.8, "r1": 4.3})
    code, got = web("/api/compare", {"id": a["id"], "survey": "name,x_m,y_m\na,0,4"})
    assert code == 400 and "another window" in got["error"]
    assert web("/api/plan", [1])[0] == 400
    assert web("/scenes/city.html")[0] == 200
    for bad in ("/scenes/../server.py", "/scenes/%2e%2e/README.md", "/scenes/validate.py", "/scenes/previews/none.jpg"):
        assert web(bad)[0] == 404


@pytest.mark.skipif(not shutil.which("node"), reason="needs Node.js")
def test_scene_to_image(web, tmp_path):
    """The whole way: trace the park, simulate two passes, form the image and find the reflectors."""
    code = """const {SCENES}=require('./scenes.js'),S=require('./scan.js');const s=SCENES.park();s.resetMovers();const p=s.pathAt(0.1*s.length);
    const place={x:p.x,z:p.z,yaw:p.yaw,height:1.2};console.log(JSON.stringify({place,view:S.capture(s,place,{rays:15000,passes:2,seconds:15})}))"""
    sent = json.loads(subprocess.run(["node", "-e", code], cwd=server.SCENE_FOLDER, capture_output=True, check=True, text=True).stdout)
    status, scan = web("/api/scan_scene", {**sent, "scene": "park", "length_m": 0.6, "step_mm": 2, "heights": [0, 0.3]})
    assert status == 200, scan
    assert len(scan["names"]) == 2 and scan["simulated"] and scan["truth"]["scene"] == "Park"
    assert not [n for n in os.listdir(tmp_path) if n.endswith(".part")]
    t = min(scan["truth"]["targets"], key=lambda t: abs(t["x"]))
    r = float(np.hypot(t["y"], t["z"]))
    status, scan = web("/api/calibrate", {"known_m": r})
    assert status == 200 and abs(scan["delay_mm"] - 12) < 2, scan
    status, im = web("/api/image", {"x0": -2, "x1": 2, "r0": 2.4, "r1": 8.4})
    assert status == 200 and im["outline"] is not None
    survey = "name,x_m,y_m,z_m\n" + "\n".join(f"{t['name']},{t['x']},{t['y']},{t['z']}" for t in scan["truth"]["targets"] if abs(t["x"]) < 2)
    status, c = web("/api/compare", {"id": im["id"], "survey": survey, "reach_cm": 5})
    assert c["matched"] >= 3 and c["rmse"] < 0.004, c
    assert web("/api/scan_scene", {**sent, "scene": "park", "length_m": 0.6, "heights": [0]})[0] == 400
