"""3D points from passes at several heights, checked against known positions. All data here is simulated."""

import csv
import dataclasses

import numpy as np
import pytest

import radar_sar_suite  # noqa: F401  (makes radar_range importable)
import radar_range as rr
from radar_sar_suite import height

P = dataclasses.replace(rr.read_profile(rr.DEFAULT_PROFILE), chirps=2)
AREA = (-0.35, 0.35), (3.6, 4.4)


def at(x, r, z, strength=1.0):
    """A target at height z whose distance from a slider at height 0 is r."""
    return x, float(np.sqrt(r * r - z * z)), z, strength


def cloud_of(targets, heights, area=AREA, motion=0.0, seed=1, shifts=None, **kw):
    passes = height.simulate_passes(P, np.array(targets), heights, length=0.4, step=0.003, motion_mm=motion, seed=seed, shifts=shifts)
    return height.point_cloud(passes, *area, z=(-1.5, 1.5), focus=motion > 0, **kw)


def errors(cloud, targets):
    """(height error, stated error) of each target; every target must be there exactly once."""
    out = []
    for x, _, z, _ in targets:
        near = [q for q in cloud["points"] if abs(q["x"] - x) < 0.03]
        assert len(near) == 1, (x, cloud["points"], cloud["left_out"])
        out.append((near[0]["z"] - z, near[0]["error_z"]))
    return np.array(out)


def test_geometry_gives_the_side_as_well():
    for z in (-0.8, 0.0, 0.2, 1.3):
        h = np.array([0.0, 0.3])
        assert height._line(h, np.hypot(3.0, z - h)) == pytest.approx((z, 3.0))


def test_heights_above_and_below_the_slider():
    targets = [at(-0.25, 3.8, -0.6), at(0.0, 4.0, 0.0), at(0.25, 4.2, 0.8)]
    cloud = cloud_of(targets, [0.0, 0.3])
    assert len(cloud["points"]) == 3 and all(q["passes"] == 2 for q in cloud["points"])
    assert np.abs(errors(cloud, targets)[:, 0]).max() < 0.003  # perfect placement, so only noise is left
    for q, t in zip(sorted(cloud["points"], key=lambda q: q["x"]), targets):
        assert q["y"] == pytest.approx(t[1], abs=0.003)


def test_same_distance_but_different_heights():
    targets = [at(-0.15, 4.0, -0.7), at(0.15, 4.0, 0.7)]
    assert np.abs(errors(cloud_of(targets, [0.0, 0.3]), targets)[:, 0]).max() < 0.003


def test_targets_hidden_in_one_another_are_not_given_a_confident_height():
    """Same x and same distance from the first pass: they cannot be told apart there."""
    for heights in ([0.0, 0.3], [0.0, 0.3, 0.6]):
        cloud = cloud_of([at(0.0, 4.0, -0.6), at(0.0, 4.0, 0.8)], heights)
        assert all(min(abs(q["z"] + 0.6), abs(q["z"] - 0.8)) < 3 * q["error_z"] for q in cloud["points"])
        assert cloud["points"] or cloud["left_out"]


@pytest.mark.parametrize("seed", [1, 2])
def test_wobble_in_every_pass(seed):
    targets = [at(-0.25, 3.8, -0.6), at(0.0, 4.0, 0.1), at(0.25, 4.2, 0.8)]
    e = errors(cloud_of(targets, [0.0, 0.3, 0.6], motion=1.0, seed=seed), targets)
    assert np.abs(e[:, 0]).max() < 0.02 and (np.abs(e[:, 0]) < 3 * e[:, 1]).all()


def test_stated_uncertainty_matches_real_errors():
    """Hidden placement errors of the stated size, different in every pass and trial."""
    place, ratio, plain, helped = height.Placement(), [], [], []
    rng = np.random.default_rng(5)
    for seed in range(5):
        targets = [at(-0.25, rng.uniform(3.7, 3.9), rng.uniform(-0.8, 0.8)), at(0.0, 4.0, rng.uniform(-0.5, 0.5)), at(0.25, rng.uniform(4.1, 4.3), rng.uniform(-0.8, 0.8))]
        shifts = rng.normal(size=(3, 5)) * place.sigmas()
        passes = height.simulate_passes(P, np.array(targets), [0.0, 0.15, 0.3], length=0.4, step=0.003, seed=seed, shifts=shifts)
        measured = height.measure_passes(passes, *AREA, z=(-1.5, 1.5), focus=False)
        for known, into in ((None, plain), (targets[1][:3], helped)):
            cloud = height.solve_heights(measured, reference=known)
            e = errors(cloud, [targets[0], targets[2]])
            ratio.append(e[:, 0] / e[:, 1])
            into.extend(e[:, 0])
    ratio = np.array(ratio)
    assert np.abs(ratio).max() < 4 and 0.4 < np.sqrt(np.mean(ratio ** 2)) < 1.6
    rms = [float(np.sqrt(np.mean(np.square(v)))) for v in (plain, helped)]
    assert rms[1] < 0.6 * rms[0] and rms[0] < 0.04  # a reference reflector removes most of it


@pytest.mark.parametrize("wrong", [0.001, 0.002])
def test_wrong_pass_height(wrong):
    targets, shifts = [at(-0.2, 3.8, -0.6), at(0.2, 4.1, 0.5)], np.zeros((2, 5))
    shifts[1, 2] = wrong
    e = errors(cloud_of(targets, [0.0, 0.3], shifts=shifts), targets)
    assert np.abs(e[:, 0]).max() < 0.01 and (np.abs(e[:, 0]) < e[:, 1]).all()


def test_too_small_a_spacing_is_never_confident():
    target, shifts = [at(0.0, 4.0, 0.5)], np.zeros((2, 5))
    shifts[1, 1] = 0.001  # the second pass 1 mm too far forward
    cloud = cloud_of(target, [0.0, 0.005], shifts=shifts)
    assert cloud["points"] == [] and any("larger spacing" in t for t in cloud["warnings"])
    assert any((q["error_z"] or 0) > 0.25 for q in cloud["left_out"])
    cloud = cloud_of(target, [0.0, 0.04], shifts=shifts)
    (error, stated), = errors(cloud, target)
    assert stated > 0.08 and abs(error) < 3 * stated and any("uncertain by about" in t for t in cloud["warnings"])


def test_noise_alone_gives_no_points():
    cloud = cloud_of([(0.0, 4.0, 0.0, 1e-9)], [0.0, 0.3], motion=1.0)
    assert cloud["points"] == [] and any("no target is clear enough" in t for t in cloud["warnings"])


def test_wobble_too_fast_to_follow_is_reported():
    passes = height.simulate_passes(P, np.array([at(-0.2, 3.9, 0.3), at(0.1, 4.1, -0.3)]), [0.0], length=0.4, step=0.004, motion_mm=4.0)
    got = height.pass_targets(passes[0][0], *AREA)
    assert got["slipped"] and all(t["er"] > 0.0015 for t in got["targets"])


def test_strong_echoes_do_not_overflow():
    targets = [at(-0.2, 3.9, 0.3, 25.0), at(0.2, 4.1, -0.3, 25.0)]
    passes = height.simulate_passes(P, np.array(targets), [0.0], length=0.4, step=0.001, motion_mm=1.0)
    assert np.abs(passes[0][0].echo.real).max() > 10_000
    got = height.pass_targets(passes[0][0], *AREA)
    assert got["focused"] and [t["r"] for t in sorted(got["targets"], key=lambda t: t["x"])] == pytest.approx([3.9, 4.1], abs=0.0005)


def test_receivers_running_against_the_motion():
    scan = height.simulate_passes(P, np.array([at(-0.2, 3.9, 0.3), at(0.1, 4.1, -0.3)]), [0.0], length=0.4, step=0.003)[0][0]
    mirrored = dataclasses.replace(scan, x=-scan.x, rx_sign=-1)
    got = sorted(height.pass_targets(mirrored, *AREA, focus=False)["targets"], key=lambda t: t["x"])
    assert [(t["x"], t["r"]) for t in got] == [pytest.approx((-0.1, 4.1), abs=0.0005), pytest.approx((0.2, 3.9), abs=0.0005)]


def test_bad_requests_are_refused():
    passes = height.simulate_passes(P, np.array([at(0.0, 4.0, 0.0)]), [0.2, 0.2], length=0.1, step=0.004)
    with pytest.raises(ValueError, match="same height"):
        height.point_cloud(passes, *AREA)
    with pytest.raises(ValueError, match="two passes"):
        height.point_cloud(passes[:1], *AREA)


def test_planner():
    good = height.plan_heights(P, [0.0, 0.3, 0.6], 4.0, 40, 0.6, reference=True)
    assert good["problems"] == [] and good["error_z"] < 0.01
    # By hand: two passes with 1 mm forward error each give sqrt(2) * 1 mm * distance / spacing
    only = height.Placement(height=0, forward=0.001, along=0, turn=0)
    assert height.plan_heights(P, [0.0, 0.2], 4.0, 60, 0.6, placement=only)["error_z"] == pytest.approx(0.0283, rel=0.05)
    near, far = (height.plan_heights(P, [0.0, 0.3], d, 40)["error_z"] for d in (4.0, 8.0))
    assert far == pytest.approx(2 * near, rel=0.1)
    assert any("larger height difference" in t for t in height.plan_heights(P, [0.0, 0.01], 4.0)["problems"])
    assert height.plan_heights(P, [0.1, 0.1], 4.0)["error_z"] is None


def test_files_carry_the_points_and_say_simulated(tmp_path):
    ezdxf = pytest.importorskip("ezdxf")
    point = {"x": 0.1, "y": 3.9, "z": -0.6, "strength": 0.0, "error_z": 0.01, "passes": 3, "reference": False}
    for simulated, mark, layer in ((True, "SIMULATED DATA", "SIMULATED_SAR_POINTS"), (None, "may be SIMULATED", "MAYBE_SIMULATED_SAR_POINTS"), (False, None, "SAR_POINTS")):
        cloud, paths = {"points": [point, dict(point, z=0.4)], "simulated": simulated}, [str(tmp_path / f"c.{e}") for e in ("csv", "ply", "dxf")]
        for write, path in zip((height.write_csv, height.write_ply, height.write_dxf), paths):
            write(path, cloud)
        table, ply = (open(p, encoding="utf-8").read().splitlines() for p in paths[:2])
        assert (table[0].startswith("# ") and mark in table[0]) if mark else "SIMULATED" not in "".join(table)
        rows = list(csv.DictReader(t for t in table if not t.startswith("#")))
        assert len(rows) == 2 and float(rows[0]["z_m"]) == -0.6 and rows[0]["passes"] == "3"
        assert any(t.startswith("comment") and mark in t for t in ply) if mark else "SIMULATED" not in "".join(ply)
        assert "element vertex 2" in ply and len(ply) - ply.index("end_header") - 1 == 2
        doc = ezdxf.readfile(paths[2])
        dots = doc.modelspace().query("POINT")
        assert [tuple(d.dxf.location) for d in dots] == [(0.1, 3.9, -0.6), (0.1, 3.9, 0.4)] and {d.dxf.layer for d in dots} == {layer}
        assert [mark in t.dxf.text for t in doc.modelspace().query("TEXT")] == ([True] if mark else [])


def test_simulated_data_is_marked_from_the_scans():
    passes = height.simulate_passes(P, np.array([at(0.0, 4.0, 0.2)]), [0.0, 0.3], length=0.3, step=0.003)
    ask = dict(x=(-0.1, 0.1), r=(3.8, 4.2), focus=False)
    assert height.point_cloud(passes, **ask)["simulated"] is True
    assert height.point_cloud([(dataclasses.replace(s, info={}), h) for s, h in passes], **ask)["simulated"] is None
    assert height.point_cloud(passes, simulated=False, **ask)["simulated"] is True
