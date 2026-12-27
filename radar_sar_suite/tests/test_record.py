"""The recording generator: speed-up accuracy, moving points and agreement with the radar equation."""

import dataclasses
import time

import numpy as np
from radar_sar_suite import core, simulate
from radar_sar_suite.server import DEFAULT_PROFILE, read_profile

P = dataclasses.replace(read_profile(DEFAULT_PROFILE), chirps=1)


def test_tones_equal_the_direct_sum():
    rng = np.random.default_rng(1)
    f = np.concatenate([[0.0, 0.4999, 1e-6], rng.uniform(0, 0.5, 500)])
    a = rng.normal(size=len(f)) + 1j * rng.normal(size=len(f))
    want = np.exp(2j * np.pi * np.outer(np.arange(P.samples), f)) @ a
    assert np.abs(simulate.Tones(P.samples)(f, a) - want).max() < 1e-4 * np.abs(want).max()


def test_strength_follows_the_radar_equation():
    db = lambda v: 10 * np.log10(v)
    snr = 12 + 20 + 20 * np.log10(core.wavelength(P)) - 30 * np.log10(4 * np.pi) - 12 - 5 + 174 - db(P.sample_rate)
    assert abs(db(6000 ** 2 / (2 * 60 ** 2)) - snr) < 1


def mover(speed):
    """One point 4 m ahead that moves to the right."""
    pose = [[-1 + speed * 0.1 * k, 4, 0, 0] for k in range(600)]
    return {"step_s": 0.1, "look_s": 0.5, "points": np.zeros((1, 3)), "pose": np.array(pose, float), "amplitude": np.ones((120, 1))}


def test_moving_points_are_interpolated_but_do_not_sweep_back():
    m = mover(1.0)
    assert np.allclose(simulate.moving_points([m], 1.25)[0], [0.25, 4, 0, 1])
    m["pose"][20:, 0] -= 50
    assert {round(simulate.moving_points([m], t)[0, 0]) for t in np.linspace(1.9, 2.0, 9)} <= {1, -49}


def scan(tmp_path, movers=(), points=((0.3, 4.0, 0.0, 3.0),)):
    path = str(tmp_path / "s.bin")
    simulate.record(path, P, np.array(points), [], length=0.4, step=0.002, movers=movers, delay_mm=0)
    s = core.load_scan(path, P, core.even_track(201, 0.002))
    xs, rs, _ = core.make_grid(s, -0.6, 0.6, 3.7, 4.3)
    return core.form_image(s, xs, rs, False), xs, rs


def test_still_point_is_imaged_and_a_moving_one_smears(tmp_path):
    out, xs, rs = scan(tmp_path)
    i, j = np.unravel_index(np.abs(out["image"]).argmax(), out["image"].shape)
    x, r = (xs[j], rs[i]) if out["image"].shape == (len(rs), len(xs)) else (xs[i], rs[j])
    assert abs(x - 0.3) < 0.01 and abs(r - 4) < 0.02
    m = mover(0.0)
    m["pose"][:, 0] = 0.3
    still = np.abs(scan(tmp_path, [m], [(0, 4, 0, 0)])[0]["image"]).max()
    m["pose"][:, 0] = 0.3 + 0.05 * 0.1 * np.arange(600)
    assert np.abs(scan(tmp_path, [m], [(0, 4, 0, 0)])[0]["image"]).max() < 0.5 * still


def test_large_scene_is_fast_enough(tmp_path):
    rng = np.random.default_rng(1)
    q = np.column_stack([rng.uniform(-5, 5, 60000), rng.uniform(2, 30, 60000), rng.uniform(-1, 3, 60000), np.full(60000, 0.05)])
    t = time.time()
    simulate.record(str(tmp_path / "b.bin"), P, q, [], length=0.1, step=0.001)
    print(f"{(time.time() - t) * 10:.0f} s for a 1 m scan")
    assert time.time() - t < 20
