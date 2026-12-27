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
    points = walk.join(seen)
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
    ask = {"length_m": 2, "speed_m_s": 1.5, "frame_ms": 1, "drift_mm": 0, "jitter_mm": 0, "turn_deg": 3}
    code, got = web("/api/walk", ask)
    assert code == 200 and got["simulated"] and got["score"]["matched"] == len(got["score"]["rows"]) > 0
    for change, words in (({"speed_m_s": 3}, "frame period"), ({"length_m": 100}, "2 to 15 m"), ({"jitter_mm": -1}, "quick errors"), ({"frame_ms": 0.1}, "0.75"), ({"seed": -1}, "seed"), ({"turn_deg": 40}, "15 degrees"), ({"angle_deg": 9}, "angle error"), ({"bob_mm": "x"}, "bob mm")):
        code, got = web("/api/walk", {**ask, **change})
        assert code == 400 and words in got["error"], (change, got)


def true_path_errors(w, path):
    """Each piece's path error and its slope, as correct() describes them."""
    out = []
    for part in walk.pieces(path):
        at, off = path[part], path[part] - w.path[part]
        c = np.polynomial.polynomial.polyfit(at[:, 0] - (at[0, 0] + at[-1, 0]) / 2, off, 1)
        out.append(np.r_[c[0], c[1]])
    return out


def test_misplacement_follows_from_the_path_error(short):
    path = walk.track(short, 0.02, 0, 3)
    out, errors, left, raw = walk.make_map(short, path, False), true_path_errors(short, path), [], []
    for p in out["points"]:
        t = min(short.targets, key=lambda t: np.hypot(t["x"] - p["x"], t["y"] - p["y"]))
        for i, x, y in p["seen"]:
            off = np.array([x - t["x"], y - t["y"]])
            raw.append(off)
            left.append(off - walk._shift(np.array([x - out["images"][i]["middle"]]), np.array([y])) @ errors[i])
    assert np.median(np.abs(left)) < 0.15 * np.median(np.abs(raw))


@pytest.fixture(scope="module")
def drifted():
    w = walk.simulate(P, length=5.0, speed=1.5, seed=5)
    return w, walk.make_map(w, walk.track(w, 0.03, 0.0005, 5), True)


def test_surveyed_reflectors_remove_most_of_the_drift(drifted):
    w, out = drifted
    known = walk.survey(w.targets, 3, 0.002, 5)
    names, span = {k["name"] for k in known}, (0.3, 4.7)
    fixed = walk.correct(out, known, 0.03, 0.0005, 0.002, 1.5)
    before, after = walk.score(out["points"], w.targets, span, names), walk.score(fixed["points"], w.targets, span, names)
    assert not names & {r["name"] for r in after["rows"]} and after["matched"] == len(after["rows"]) >= 2
    assert after["rmse"] < 0.35 * before["rmse"] and fixed["warnings"] == []
    assert sum(p["surveyed"] is not None for p in fixed["points"]) == 3
    # The picture moves with the points: its brightest spots lie on the true reflectors
    power, xs, ys = walk.draw(out, fixed["errors"])
    t = next(t for t in w.targets if t["name"] in {r["name"] for r in after["rows"]})
    near = np.where((np.abs(xs - t["x"]) < 0.15) & (np.abs(ys[:, None] - t["y"]) < 0.15), power, 0)
    row, col = np.unravel_index(near.argmax(), near.shape)
    assert np.hypot(xs[col] - t["x"], ys[row] - t["y"]) < 0.03


def test_a_wrong_survey_is_noticed(drifted):
    w, out = drifted
    known = walk.survey(w.targets, 4, 0.002, 5)
    known[1]["x"] += 0.1
    warnings = walk.correct(out, known, 0.03, 0.0005, 0.002, 1.5)["warnings"]
    assert len(warnings) == 1 and warnings[0].startswith(known[1]["name"] + " does not fit")
    known[1]["x"] += 5
    assert any("did not find it" in t for t in walk.correct(out, known, 0.03, 0.0005, 0.002, 1.5)["warnings"])


def test_survey_choice_is_checked(short):
    many = [{"name": str(i), "x": float(i), "y": 3.0} for i in range(6)]
    assert walk.survey(many, 0, 0.002) == [] and [k["name"] for k in walk.survey(many, 3, 0)] == ["0", "2", "5"]
    for count, targets in ((1, many), (5, many), (-1, many), (2, many[:3])):
        with pytest.raises(ValueError):
            walk.survey(targets, count, 0.002)


@pytest.fixture(scope="module")
def turning():
    return walk.simulate(P, length=3.0, speed=1.5, turn=3)


def test_turning_is_harmless_when_the_angles_are_known(turning):
    path, axis = walk.carry(turning, turning.path)
    assert np.allclose(path, turning.path) and np.ptp(axis[:, 1]) > 0.05
    out = walk.make_map(turning, path, False, axis=axis)
    s = walk.score(out["points"], turning.targets, SPAN)
    assert s["matched"] == len(s["rows"]) and s["extra"] == 0 and s["rmse"] < 0.001


def test_ignored_turning_is_seen_in_the_map(turning):
    path, axis = walk.carry(turning, turning.path, use=False)
    assert np.all(axis == [1, 0, 0]) and np.std(path - turning.path, axis=0).max() > 0.002
    s = walk.score(walk.make_map(turning, path, False, axis=axis)["points"], turning.targets, SPAN)
    assert s["matched"] < len(s["rows"]) or s["extra"] > 0 or s["rmse"] > 0.01


def test_angle_and_mounting_errors_move_the_radar_as_expected(turning, short):
    angle = walk.carry(turning, turning.path, angle=0.5, distance=0.2)[0] - turning.path
    # Tilting moves a radar hanging 200 mm down sideways, hardly up or down
    assert np.sqrt(np.mean(angle[:, :2] ** 2)) == pytest.approx(0.2 * np.radians(0.5), rel=0.3) and np.abs(angle[:, 2]).max() < 1e-3
    assert np.ptp(walk.carry(short, short.path, mounting=0.005)[0] - short.path, axis=0).max() < 1e-9  # without turning only a fixed shift
    assert np.ptp(walk.carry(turning, turning.path, mounting=0.005)[0] - turning.path, axis=0).max() > 1e-4
    for bad in ({"angle": -1}, {"distance": 2}, {"mounting": 0.1}):
        with pytest.raises(ValueError):
            walk.carry(turning, turning.path, **bad)


def test_turned_receivers_are_placed_where_they_are():
    """Exact echoes of one point for a board turned by 20 degrees focus only when the turn is known."""
    x, turn = core.even_track(201, 0.002), np.radians(20)
    axis, y, z = np.array([np.cos(turn), np.sin(turn), 0]), 4.0, -1.2
    n, echo = np.arange(P.samples), np.empty((201, 4, P.samples), np.complex64)
    for k, o in enumerate(core.rx_offsets(P)):
        tau = (np.sqrt(x ** 2 + y ** 2 + z ** 2) + np.sqrt((x + o * axis[0]) ** 2 + (y - o * axis[1]) ** 2 + z ** 2)) / core.C
        echo[:, k] = np.exp(2j * np.pi * ((P.first_sample_hz + P.slope * n / P.sample_rate) * tau[:, None] - 0.5 * P.slope * tau[:, None] ** 2))
    size = {}
    for name, a in (("known", np.tile(axis, (201, 1))), ("ignored", None)):
        scan = core.Scan(P, echo, x, np.zeros(201), np.ones(201, bool), lift=np.full(201, 1.2), axis=a)
        stack = core.backproject(scan, core.range_lines(scan, 6), np.array([0.0, 0.01]), np.array([y, y + 0.01]))[:, 0, 0]
        size[name] = abs(stack.sum()) / np.abs(stack).sum()
    assert size["known"] > 0.999 and size["ignored"] < 0.9
