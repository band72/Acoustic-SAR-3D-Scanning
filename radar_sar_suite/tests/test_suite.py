"""Run from the project folder: python -m pytest radar_sar_suite/tests"""

import dataclasses
import json
import os
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import numpy as np
import pytest

import radar_sar_suite  # noqa: F401  (makes radar_range importable)
import radar_range as rr
from radar_sar_suite import core, server, simulate

P = dataclasses.replace(rr.read_profile(rr.DEFAULT_PROFILE), chirps=2)


def scan_of(tmp_path, scene, motion=0.0, **kw):
    path = str(tmp_path / f"{scene}.bin")
    info = simulate.simulate(path, P, scene, length=0.6, step=0.0015, motion_mm=motion, **kw)
    s = core.load_scan(path, P, core.even_track(info["frames"], info["step_m"]))
    s.delay_m = info["delay_mm"] / 1000
    return s, info


def image_of(s, x, r, focus=False):
    xs, rs, _ = core.make_grid(s, *x, *r)
    out = core.form_image(s, xs, rs, focus)
    return out, core.refine(s, out, core.find_targets(out["image"], xs, rs, 0.012, 0.076), xs, rs, 0.012, 0.076)


def test_reflectors_are_placed_within_a_millimeter(tmp_path):
    s, info = scan_of(tmp_path, "reflectors")
    out, found = image_of(s, (-1.5, 1.5), (2.7, 5.3))
    result = core.compare(found, info["targets"][:3])
    assert result["matched"] == 3 and result["rmse"] < 0.001
    first = info["targets"][0]
    assert len([t for t in found if abs(t["x"] - first["x"]) < 0.02 and abs(t["r"] - np.hypot(first["y"], first["z"])) < 0.05]) == 1


def test_resolution_matches_theory(tmp_path):
    s, _ = scan_of(tmp_path, "pairs")
    _, found = image_of(s, (-1.1, -0.7), (3.8, 4.2))
    theory = core.cross_resolution(P, s.aperture, 4.0)
    assert len([t for t in found if t["db"] > -3]) == 2
    assert 0.9 * theory < found[0]["width"] < 1.7 * theory  # the taper widens it by about 1.4


def test_autofocus_recovers_hidden_motion(tmp_path):
    s, info = scan_of(tmp_path, "reflectors", motion=1.5)
    out, found = image_of(s, (-1.5, 1.5), (2.7, 5.3), focus=True)
    assert out["focused"] and out["after"] > 3 * out["before"]
    result = core.compare(found, info["targets"][:3], 0.05)
    assert result["matched"] == 3 and result["rmse"] < 0.005
    rng = np.random.default_rng(info["seed"])
    simulate.build_scene("reflectors", rng)
    true = simulate.motion_error(len(s.x), 0.0015, rng)
    got = out["phase"] * core.wavelength(P) / (4 * np.pi)
    left = (got - true)[20:-20]
    left -= np.polyval(np.polyfit(s.x[20:-20], left, 1), s.x[20:-20])
    assert left.std() < 0.0002


def test_autofocus_leaves_a_good_image_alone(tmp_path):
    s, info = scan_of(tmp_path, "reflectors")
    _, found = image_of(s, (-1.5, 1.5), (2.7, 5.3), focus=True)
    assert core.compare(found, info["targets"][:3])["rmse"] < 0.002


def test_lost_frames_are_skipped(tmp_path):
    s, info = scan_of(tmp_path, "reflectors")
    path = str(tmp_path / "reflectors.bin")
    data = np.memmap(path, dtype="<i2", mode="r+")
    data[100 * P.frame_bytes // 2: 100 * P.frame_bytes // 2 + 728] = 0
    data.flush()
    again = core.load_scan(path, P, s.x)
    assert (~again.good).sum() == 1 and not again.good[100]


def test_compare_pairs_each_target_once():
    found = [{"x": 0.0, "r": 5.0}, {"x": 1.0, "r": 5.0}]
    survey = [{"name": "a", "x": 0.01, "y": 3.0, "z": 4.0}, {"name": "b", "x": 0.02, "y": 5.0, "z": 0.0}, {"name": "c", "x": 3.0, "y": 5.0}]
    r = core.compare(found, survey, 0.25)
    assert r["matched"] == 1 and [q["found"] for q in r["rows"]] == [True, False, False]
    assert r["rmse"] == pytest.approx(0.01)
    assert core.compare([], survey)["matched"] == 0


def test_plan_warns_about_real_problems():
    good = core.plan(P, 1.0, 0.02, 0.05, 4.0, 30)
    assert good["problems"] == [] and good["frames"] == 1001 and 0.009 < good["cross"] < 0.011
    assert "false copies" in core.plan(P, 1.0, 0.1, 0.05, 4.0, 30)["problems"][0]
    assert any("reaches" in t for t in core.plan(P, 1.0, 0.02, 0.05, 60.0, 30)["problems"])


@pytest.fixture
def api(tmp_path, monkeypatch):
    monkeypatch.setattr(server, "DATA", str(tmp_path))
    monkeypatch.setattr(server, "SUITE", server.Suite())
    http = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
    threading.Thread(target=http.serve_forever, daemon=True).start()

    def call(action, body=None, **headers):
        req = urllib.request.Request(f"http://127.0.0.1:{http.server_address[1]}/api/{action}", json.dumps(body or {}).encode(), {"Content-Type": "application/json", **headers})
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)
    yield call
    http.shutdown()


def test_whole_workflow_through_the_server(api, tmp_path):
    assert api("image")[0] == 400
    code, scan = api("simulate", {"scene": "reflectors", "length_m": 0.5, "step_mm": 2, "motion_mm": 0, "seed": 3})
    assert code == 200 and scan["simulated"] and scan["frames"] == 251
    assert len(api("ranges", {"far_m": 8})[1]["db"]) > 500
    t = scan["truth"]["targets"][1]
    code, scan = api("calibrate", {"known_m": float(np.hypot(t["y"], t["z"]))})
    assert code == 200 and scan["delay_mm"] == pytest.approx(12, abs=1)
    code, image = api("image", {"x0": -0.5, "x1": 0.5, "r0": 3.5, "r1": 4.5})
    assert code == 200 and len(image["targets"]) >= 1
    code, r = api("compare", {"survey": f"name,x_m,y_m,z_m\nR2,{t['x']},{t['y']},{t['z']}\n"})
    assert code == 200 and r["matched"] == 1 and r["rmse"] < 0.002
    assert api("compare", {"survey": "name,x_m,y_m\nR2,abc,4\n"})[0] == 400


def test_server_refuses_other_sites_and_bad_input(api):
    assert api("status", Host="evil.example")[0] == 403
    assert api("status", **{"Content-Type": "text/plain"})[0] == 404
    assert api("load", {"path": "/etc/passwd"})[0] == 400
    assert api("plan", {"length_m": "x"})[0] == 400


def test_radar_script_carries_the_plan(api, tmp_path):
    q = {"length_m": 1, "speed_mm_s": 20, "frame_ms": 50, "chirps": 4, "distance_m": 4, "angle_deg": 30}
    text = api("script", q)[1]["text"]
    path = tmp_path / "scan.lua"
    path.write_text(text)
    assert "\nFRAMES = 1001 " in text + " " or "\nFRAMES = 1001\n" in text
    assert rr.read_profile(str(path)).chirps == 4 and "RfLdoBypassConfig(0x3)" in text and "bench" not in text.lower()
