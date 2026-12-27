"""Damaged files, wrong settings and wrongly placed passes must be noticed."""

import json
import os

import numpy as np
import pytest
from radar_sar_suite import core, height, server, simulate
from test_checks import P, web  # noqa: F401 (web is a fixture)

SMALL = {"scene": "reflectors", "length_m": 0.3, "step_mm": 3}
VIEW = {"points": [[0, 4, 0, 1]], "targets": [], "passes": [{}], "outline": []}
SCAN = {"scene": "park", "length_m": 0.06, "step_mm": 2, "heights": [0]}


def test_one_damaged_file_does_not_hide_the_others(web, tmp_path):
    good = web("/api/simulate", SMALL)[1]["name"]
    for name, text in (("deep", "[" * 100_000), ("list", "[1]"), ("endless", '{"simulated": true, "step_m": Infinity, "chirps": 4, "targets": []}')):
        (tmp_path / f"{name}.bin").write_bytes((tmp_path / good).read_bytes())
        (tmp_path / f"{name}.json").write_text(text)
    os.symlink(tmp_path / "nowhere", tmp_path / "gone.bin")
    code, got = web("/api/status", {})
    assert code == 200 and {f["name"] for f in got["files"]} == {good, "deep.bin", "list.bin", "endless.bin"}
    for name in ("deep", "list", "endless"):
        code, got = web("/api/load", {"path": name + ".bin", "chirps": 4, "speed_mm_s": 60, "frame_ms": 50})
        assert code == 200 and got["simulated"] and got["length"] > 0, got
    info = json.loads((tmp_path / good).with_suffix(".json").read_text())
    for outline in ({"a": 1}, "text", [[1, 2], [3]], None):
        (tmp_path / good).with_suffix(".json").write_text(json.dumps({**info, "outline": outline}))
        assert web("/api/load", {"path": good})[0] == 200
        assert web("/api/image", {"x0": -0.2, "x1": 0.2, "r0": 3.8, "r1": 4.2})[0] == 200, outline
    (tmp_path / "empty.bin").write_bytes(b"")
    code, got = web("/api/load", {"path": "empty.bin", "chirps": 4, "speed_mm_s": 20, "frame_ms": 50})
    assert code == 400 and "Ethernet" in got["error"]


def test_shortened_or_misread_recordings_are_noticed(web, tmp_path):
    name = web("/api/simulate", SMALL)[1]["name"]
    data, frame = (tmp_path / name).read_bytes(), 4 * 900 * 16
    (tmp_path / "real.bin").write_bytes(b"\1\0" * 14 + data[28:])
    ask = {"path": "real.bin", "speed_mm_s": 60, "frame_ms": 50}
    for chirps, warned in ((4, False), (1, True), (2, True)):
        assert web("/api/load", {**ask, "chirps": chirps})[0] == 200
        text = " ".join(web("/api/ranges", {"far_m": 8})[1]["warnings"])
        assert ("4 chirps" in text) == warned, (chirps, text)
    whole = web("/api/load", {"path": name})[1]
    (tmp_path / name).write_bytes(data[:81 * frame])
    cut = web("/api/load", {"path": name})[1]
    got = web("/api/ranges", {"far_m": 8})[1]
    assert "81 of 101" in " ".join(got["warnings"]) and got["x0"] == pytest.approx(-whole["length"] / 2) and cut["frames"] == 81


def test_swapped_signals_are_noticed_at_any_view(web, tmp_path):
    web("/api/simulate", SMALL)
    name = web("/api/status", {})[1]["files"][0]["name"]
    for swap in (False, True):
        web("/api/load", {"path": name, "swap_iq": swap})
        text = " ".join(web("/api/ranges", {"far_m": 10})[1]["warnings"])
        assert ("I and Q" in text) == swap


def test_scene_scans_check_what_they_are_sent(web, tmp_path):
    mover = {"step_s": 0.5, "look_s": 1, "pose": [[0, 5, 0, 0], [0.1, 5, 0, 0]], "points": [[0, 0, 0]], "amplitude": [[1.0]]}
    ok = {**SCAN, "view": {**VIEW, "passes": [{"movers": [mover]}]}}
    assert web("/api/scan_scene", ok)[0] == 200
    before = sorted(os.listdir(tmp_path))
    bad = [{"view": v} for v in ("text", [1], 5)] + [{"heights": h} for h in (5, [None], [[0]], [0, float("nan")], "ab")]
    bad += [{"view": {**VIEW, k: v}} for k, vs in {"points": ([{}], "x", [[1, 2]]), "passes": (5, "x", [None], [{"movers": None}], [{"movers": [{}]}], [{"movers": [1]}]),
                                                    "targets": ([1], [{}], "x", [{"name": "a", "x": float("nan"), "y": 1, "z": 0, "amplitude": 1}]), "outline": ("x", 5, [[1]])}.items() for v in vs]
    bad += [{"view": {**VIEW, "passes": [{"movers": [{**mover, **c}]}]}} for c in ({"step_s": 0}, {"look_s": 0}, {"step_s": "x"}, {"pose": mover["pose"][:1]}, {"amplitude": [[1.0, 2.0]]}, {"amplitude": []})]
    bad += [{"motion_mm": 1e8}, {"motion_mm": -1}, {"heights": [0, 0.6, 0.3], "view": {**VIEW, "passes": [{}] * 3}}]
    for change in bad:
        code, got = web("/api/scan_scene", {**SCAN, "view": VIEW, **change})
        assert code == 400 and "object" not in got["error"].lower().replace("objects", ""), (change, code, got)
    assert sorted(os.listdir(tmp_path)) == before
    names = {web("/api/scan_scene", {**SCAN, "view": VIEW})[1]["name"] for _ in range(3)}
    assert len(names) == 3


def test_failed_scan_leaves_no_files(web, tmp_path, monkeypatch):
    real, calls = simulate.record, []

    def record(*a, **k):
        calls.append(1)
        if len(calls) == 2:
            raise ValueError("disk full")
        return real(*a, **k)
    monkeypatch.setattr(simulate, "record", record)
    assert web("/api/scan_scene", {**SCAN, "view": {**VIEW, "passes": [{}, {}]}, "heights": [0, 0.3]})[0] == 400
    assert os.listdir(tmp_path) == []


def test_planner_knows_the_longest_frame_period():
    p = server.Suite.profile(4)
    assert not core.plan(p, 1, 0.0005, 1.342, 4, 30)["problems"]
    assert any("1,342" in t for t in core.plan(p, 1, 0.0005, 1.4, 4, 30)["problems"])


def test_script_ends_with_the_right_advice(web):
    text = web("/api/script", {"length_m": 1, "speed_mm_s": 20, "frame_ms": 50, "chirps": 4, "distance_m": 4, "angle_deg": 30})[1]["text"]
    assert "Now read" not in text and "Now load" in text


def test_calibration_allows_for_the_measured_track(tmp_path):
    path, off = str(tmp_path / "t.bin"), -0.003
    info = simulate.record(path, P, np.array([[0, 4 - off, 0, 1.0]]), [], length=0.4, step=0.002, delay_mm=12)
    s = server.Suite()
    s.scan = core.load_scan(path, P, core.even_track(info["frames"], 0.002), np.full(info["frames"], off))
    assert s.scan.info["simulated"]  # known from the file itself
    s.calibrate({"known_m": 4})
    assert s.scan.delay_m == pytest.approx(0.012, abs=0.0003)


TARGETS = np.array([(-0.5, 3.4, -0.6), (0.0, 4.0, -0.4), (0.45, 4.4, 0.3), (0.1, 3.7, 0.5)])


def placed(heights, wrong, off, rng, reference):
    """Targets as passes would measure them, with one pass at another height than stated."""
    use, sig, seen = height.Placement(), height.Placement().sigmas(), []
    for k, h in enumerate(heights):
        x, r, *_ = height._see(TARGETS, rng.normal(size=5) * sig, h + (off if k == wrong else 0))
        seen.append([{"x": a + rng.normal() * 3e-4, "r": b + rng.normal() * 2e-4, "ex": 3e-4, "er": 2e-4, "strength": 0.0} for a, b in zip(x, r)])
    m = {"seen": seen, "heights": np.array(heights, float), "area": ((-1, 1), (3, 5), (-1.5, 1.5)), "edge": 0.3, "cross": 0.02, "profile": P, "warnings": [], "simulated": True}
    return height.solve_heights(m, use, reference=tuple(TARGETS[1]) if reference else None)


@pytest.mark.parametrize("reference", [False, True])
@pytest.mark.parametrize("heights", [(0, 0.3, 0.6), (0, 0.2, 0.4, 0.6)])
def test_wrong_pass_height_is_flagged_and_never_hidden_in_the_errors(heights, reference):
    rng, false, missed, blamed, over = np.random.default_rng(4), 0, 0, 0, []
    for i in range(24):
        k = i % len(heights)
        flagged = lambda out: [w for w in out["warnings"] if "placed wrong" in w]
        false += bool(flagged(placed(heights, k, 0, rng, reference)))
        for off in (0.01, 0.02, 0.05):
            out = placed(heights, k, off * (-1) ** i, rng, reference)
            text = flagged(out)
            missed += off >= 0.02 and bool(out["points"]) and not text
            blamed += any(f"Pass {j + 1} " in w for w in text for j in range(len(heights)) if j != k)
            for q in out["points"]:
                t = TARGETS[np.argmin(np.hypot(*(TARGETS[:, :2] - [q["x"], q["y"]]).T))]
                if text:
                    over.append(abs(q["z"] - t[2]) / q["error_z"])
    print(heights, reference, "false alarms", false, "missed", missed, "wrong pass named", blamed, "worst error/stated", max(over, default=0))
    assert false <= 1 and missed == 0 and blamed <= 1 and max(over, default=0) < 3
