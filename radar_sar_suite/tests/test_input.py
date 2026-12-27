"""Wrong input must be explained, never crash or give a false result; and the way from several passes to 3D points."""

import json
import urllib.error
import urllib.request

import numpy as np
import pytest
from radar_sar_suite import core, server
from test_checks import web  # noqa: F401 (a fixture)

PLAN = {"length_m": 1, "speed_mm_s": 20, "frame_ms": 50, "chirps": 4, "distance_m": 4, "angle_deg": 30}


@pytest.mark.parametrize("change", [{"length_m": 1e308}, {"length_m": [1]}, {"length_m": {}}, {"length_m": 10 ** 400}, {"length_m": "abc"}, {"length_m": None},
                                    {"speed_mm_s": 1e-300}, {"length_m": -1}, {"chirps": [4]}, {"chirps": 0}])
def test_plan_and_script_explain_bad_numbers(web, change):
    for action in ("plan", "script"):
        code, got = web("/api/" + action, {**PLAN, **change})
        assert code == 400 and "convert" not in got["error"] and "NoneType" not in got["error"], got


def test_surfaces_accepts_only_numbers_by_material(web):
    for bad in (None, 5, True, [1], {"soil": None}, {"soil": [1]}, {"soil": {}}, {"soil": "x"}):
        assert web("/api/surfaces", {"set": bad})[0] == 400, bad
    assert web("/api/surfaces", {"set": {"soil": 2.5}})[1] == {"adjust": {"soil": 2.5}}


def test_deeply_nested_request_is_refused(web):
    web("/api/status", {})
    base = web.__closure__ and next(c.cell_contents for c in web.__closure__ if isinstance(c.cell_contents, str))
    q = urllib.request.Request(base + "/api/plan", b'{"a":' + b"[" * 200_000 + b"]" * 200_000 + b"}", {"Content-Type": "application/json"})
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(q, timeout=20)
    assert e.value.code == 400


def test_steps_after_loading_explain_bad_values(web):
    small = {"scene": "reflectors", "length_m": 0.3, "step_mm": 3}
    first, second = web("/api/simulate", small)[1], web("/api/simulate", {**small, "length_m": 0.36})[1]
    assert first["name"] != second["name"]  # a different scan must not replace the first
    for far in (0, 0.02, 0.3, -1, -1e308, [3]):
        code, got = web("/api/ranges", {"far_m": far})
        assert code == 400 and "dimension" not in got["error"] and "array" not in got["error"], (far, got)
    area = {"x0": -0.5, "x1": 0.5, "r0": 3.8, "r1": 4.3}
    for change in ({"depth_db": 0}, {"depth_db": -5}, {"x1": -0.49}, {"r1": 3.81}):
        assert web("/api/image", {**area, **change})[0] == 400, change
    code, im = web("/api/image", area)
    assert code == 200
    for reach in (0, -5):
        assert web("/api/compare", {"id": im["id"], "survey": "name,x_m,y_m\na,0,4", "reach_cm": reach})[0] == 400


def test_reflectivity_refuses_impossible_heights():
    xs, rs = np.linspace(-1, 1, 200), np.linspace(2.5, 5, 250)
    power = 1e-4 + np.exp(-((xs[None] - 0.6) ** 2 + (rs[:, None] - 3.05) ** 2) / 2e-4)
    area, ref = (-0.6, 0.2, 3.6, 4.6), (0.6, 3.05)
    assert np.isfinite(core.reflectivity(power, xs, rs, area, ref, 0.03, 1.0, 0.5)["db"])
    for below, ref_below in ((1.0, 3.2), (1.0, 1e308), (1.0, 2.9), (3.599, 0.5)):
        with pytest.raises(ValueError):
            core.reflectivity(power, xs, rs, area, ref, 0.03, below, ref_below)


def test_passes_at_several_heights_become_points(web, tmp_path):
    points = [[-0.4, 3.6, -0.5, 1.0], [0.0, 4.0, 0.3, 1.0], [0.4, 4.3, -0.2, 1.0]]
    targets = [{"name": f"R{i}", "x": x, "y": y, "z": z, "amplitude": 1.0} for i, (x, y, z, _) in enumerate(points)]
    view = {"points": [[2.0, 6.0, 0.0, 0.01]], "targets": targets, "passes": [{}] * 3}
    code, scan = web("/api/scan_scene", {"scene": "park", "view": view, "length_m": 0.6, "step_mm": 2, "heights": [0, 0.3, 0.6]})
    assert code == 200, scan
    passes = "file,height_m\n" + "\n".join(f"{n},{h}" for n, h in zip(scan["names"], (0, 0.3, 0.6)))
    area = {"x0": -0.8, "x1": 0.8, "r0": 3.3, "r1": 4.8, "z0": -1.5, "z1": 1.5}
    assert web("/api/export", {"format": "csv"})[0] == 400  # nothing to save yet
    code, got = web("/api/cloud", {**area, "passes": passes, "reference": "0,4,0.3"})
    assert code == 200, got
    assert got["simulated"] and len(got["points"]) == 3
    for x, y, z, _ in points:
        q = min(got["points"], key=lambda q: abs(q["x"] - x))
        assert np.hypot(q["y"] - y, q["z"] - z) < 0.02, (q, x, y, z)
    assert [r["found"] for r in got["truth"]] == [True] * 3
    for kind, sign in (("csv", "SIMULATED DATA"), ("ply", "SIMULATED DATA"), ("dxf", "SIMULATED_SAR_POINTS")):
        code, out = web("/api/export", {"format": kind})
        assert code == 200 and sign in out["text"] and out["name"].endswith("." + kind)
    for bad in ({"passes": ""}, {"passes": "file,height_m\nnone.bin,0\nnone.bin,1"}, {"passes": passes.splitlines()[0] + "\n" + passes.splitlines()[1]},
                {"passes": passes, "reference": "1,2"}, {"passes": passes, "x1": -0.8}):
        code, got = web("/api/cloud", {**area, **bad})
        assert code == 400, (bad, got)
    status = web("/api/status", {})[1]
    assert status["groups"][0]["passes"] == [[n, h] for n, h in zip(scan["names"], (0, 0.3, 0.6))]
