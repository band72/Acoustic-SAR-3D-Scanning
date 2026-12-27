"""The simulated walk: imaging from a moving, bobbing radar with an imperfect tracker."""

import dataclasses

import numpy as np
import pytest
from radar_sar_suite import core, server, walk
from test_checks import web  # noqa: F401 (a fixture)

P = server.Suite.profile(1)
SPAN = (0.3, 2.7)


@pytest.fixture(scope="module")
def short():
    return walk.simulate(P, length=3.0, speed=1.5)


def mapped(w, drift, jitter, focus, seed=1):
    out = walk.make_map(w, walk.track(w, drift, jitter, seed), focus)
    return out, walk.score(out["points"], w.targets, SPAN)


def test_perfect_tracking_finds_everything_despite_the_bobbing(short):
    assert np.ptp(short.path[:, 2]) > 0.03 and np.ptp(short.path[:, 1]) > 0.02
    _, s = mapped(short, 0, 0, False)
    assert s["matched"] == len(s["rows"]) >= 2 and s["extra"] == 0 and s["rmse"] < 0.001


def test_ignoring_the_bobbing_ruins_the_map(short):
    flat = short.path.copy()
    flat[:, 1:] = flat[:, 1:].mean(axis=0)
    out = walk.make_map(short, flat, False)
    s = walk.score(out["points"], short.targets, SPAN)
    assert s["matched"] < len(s["rows"]) or s["rmse"] > 0.005 or s["extra"] > 0


def test_autofocus_helps_with_quick_errors(short):
    plain, fixed = ([mapped(short, 0, 0.0007, f, k)[1] for k in (1, 2)] for f in (False, True))
    size = lambda runs: np.mean([s["rmse"] if s["rmse"] is not None else 0.1 for s in runs])
    assert size(fixed) < 0.7 * size(plain)


def test_tracking_errors_have_the_stated_size(short):
    long = dataclasses.replace(short, time=np.arange(200_000) * 0.001, path=np.zeros((200_000, 3)))
    for drift, jitter in ((0.02, 0), (0, 0.001)):
        assert np.sqrt(np.mean(walk.track(long, drift, jitter) ** 2)) == pytest.approx(drift or jitter, rel=0.25)


def test_points_need_two_pieces_and_false_ones_are_counted():
    seen = [(1.0, 3.0, 1.0, 0), (1.01, 3.0, 0.9, 1), (2.0, 4.0, 0.8, 1), (3.0, 3.0, 0.5, 2), (3.0, 3.02, 0.5, 3)]
    points = walk.join(seen, 4)
    assert [round(q["x"], 2) for q in points] == [1.0, 3.0] and points[0]["views"] == 2
    assert walk.score(points, [{"name": "a", "x": 1.0, "y": 3.0}], (0, 5))["extra"] == 1


def test_height_above_the_ground_is_used(tmp_path):
    from radar_sar_suite import simulate
    path = str(tmp_path / "t.bin")
    p = dataclasses.replace(P, chirps=1)
    simulate.record(path, p, np.array([[0, 4, -1.2, 1.0]]), [], length=0.4, step=0.002, delay_mm=0)
    scan = core.load_scan(path, p, core.even_track(201, 0.002))
    scan.lift = np.full(201, 1.2)
    xs, rs, _ = core.make_grid(scan, -0.3, 0.3, 3.5, 4.5)
    out = core.form_image(scan, xs, rs, False)
    best = core.refine(scan, out, core.find_targets(out["image"], xs, rs, 0.05, 0.08), xs, rs)[0]
    assert (best["x"], best["r"]) == pytest.approx((0, 4), abs=0.0005)


def test_walk_screen_answers_and_checks_its_input(web):
    ask = {"length_m": 2, "speed_m_s": 1.5, "frame_ms": 1, "drift_mm": 0, "jitter_mm": 0}
    code, got = web("/api/walk", ask)
    assert code == 200 and got["simulated"] and got["score"]["matched"] == len(got["score"]["rows"]) > 0
    for change, words in (({"speed_m_s": 3}, "frame period"), ({"length_m": 100}, "2 to 15 m"), ({"jitter_mm": -1}, "quick errors"), ({"frame_ms": 0.1}, "0.75"), ({"seed": -1}, "seed"), ({"bob_mm": "x"}, "bob mm")):
        code, got = web("/api/walk", {**ask, **change})
        assert code == 400 and words in got["error"], (change, got)
