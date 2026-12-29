"""Hard cases: lost scans, damaged lines, a missing start, false fixes and long drives."""

import dataclasses
import json
import threading

import numpy as np
import pytest

from rig_fusion.config import Config, ConfigError
from rig_fusion.frames import LogError, parse_frame, parse_header
from rig_fusion.session import Session, check_log, find_drive, read_truth
from rig_fusion.solver import steady_speed


def play(frames, cfg=None, truth=True):
    known = read_truth(find_drive("demo")[1].read_text()) if truth else None
    s = Session("test", cfg or Config(), known)
    s.follow([f if isinstance(f, str) else json.dumps(f) for f in frames], threading.Event())
    return s, s.summary()


def error(summary):
    return summary["error_finished"]["average_cm"]


def test_demo_is_within_a_centimetre(frames):
    s, got = play(frames)
    assert got["state"] == "finished" and got["scans"] == 130 and error(got) < 1
    assert s.path_csv().count("\n") == 131


@pytest.mark.parametrize("gone", [{5}, {40, 41, 42}, {95, 96, 97, 98, 99}, {60, 70, 80, 90}])
def test_lost_scans_are_bridged(frames, gone):
    s, got = play([f for f in frames if f.get("seq") not in gone])
    assert got["state"] == "finished" and got["lost_scans"] == len(gone) and got["scans"] == 130
    assert error(got) < 3 and len(s.live) == 130


def test_a_long_gap_ends_the_drive_but_keeps_what_came_before(frames):
    _, got = play([f for f in frames if not 60 <= f.get("seq", 0) < 70])
    assert got["state"] == "finished" and got["scans"] == 60 and "10 frames are missing" in got["message"]


@pytest.mark.parametrize(
    "junk", ["{", "[]", "null", '{"type":"frame"}', "\x00\x01", '{"type":"frame","seq":1e400}', "[" * 100000]
)
def test_a_damaged_line_counts_as_a_lost_scan(frames, junk):
    frames[50] = junk
    _, got = play(frames)
    assert got["state"] == "finished" and got["bad_lines"] == 1 and got["lost_scans"] == 1 and error(got) < 2


def test_repeated_frame_ends_the_drive(frames):
    _, got = play([*frames[:50], frames[49], *frames[50:]])
    assert got["scans"] == 49 and "must rise" in got["message"]


def test_start_from_the_first_rtk_fix(frames):
    frames[0]["start"] = None
    frames[1]["rtk"] = frames[2]["rtk"] = None
    _, got = play(frames)
    assert got["waiting_scans"] == 2 and got["scans"] == 128 and error(got) < 10


def test_no_start_at_all_fails_with_a_reason(frames):
    frames[0]["start"] = None
    for f in frames[1:]:
        f["rtk"] = None
    _, got = play(frames)
    assert got["state"] == "failed" and "RTK" in got["message"]


def test_empty_input():
    assert play([])[1]["state"] == "failed"


def test_no_camera_no_rtk_and_no_radar_still_give_a_path(frames):
    for f in frames[1:]:
        f["camera"], f["rtk"] = [], None
    _, got = play(frames)
    assert got["state"] == "finished" and error(got) < 100
    for f in frames[1:]:
        f["radar"] = []
    _, got = play(frames)
    assert got["state"] == "finished"  # it stands still, and says so
    assert got["distance_cm"] == 0


def test_false_rtk_fixes_are_refused(frames):
    for f in frames[1 + 112 : 1 + 118]:
        f["rtk"][1] += 3
    _, got = play(frames)
    assert error(got) < 2


def test_a_short_window_still_finishes_with_the_whole_drive(frames):
    _, got = play(frames, Config(window_scans=100))
    assert error(got) < 1


def test_wrong_time_is_noticed(frames):
    for f in frames[60:]:
        f["t"] += 0.2
    assert play(frames)[1]["late_scans"] == 71


def test_snapshots_add_up_to_the_final_path(frames):
    s = Session("test", Config())
    path, after, revision = [], 0, 0

    def look():
        nonlocal after, revision
        got = s.snapshot(after, revision)
        json.dumps(got, allow_nan=False)
        for row in got["scans"]:
            path.extend([None] * (row[0] + 1 - len(path)))
            path[row[0]] = row[2:5]
        after, revision = after + len(got["scans"]), got["revision"]
        if "path" in got:
            path[got["path"]["from"] :] = got["path"]["poses"]

    for i, f in enumerate(f for f in frames if f.get("seq") != 33):
        s.feed(json.dumps(f))
        if i % 7 == 0:
            look()
    s.finish()
    look()
    assert np.abs(np.array(path) - s.fusion.path).max() < 1e-3


def test_check_reports_problems(frames):
    lines = [json.dumps(f) for f in frames]
    assert check_log(lines)["problems"] == []
    got = check_log([*lines[:20], "junk", *lines[25:]])
    assert got["missing_frames"] == 5 and got["unreadable_lines"] == 1 and len(got["problems"]) == 2
    with pytest.raises(LogError):
        check_log([])


@pytest.mark.parametrize(
    "change", [{"version": 2}, {"dt": 0}, {"dt": "x"}, {"format": "other"}, {"start": [1, 2]}, {"dt": True}]
)
def test_bad_headers(frames, change):
    with pytest.raises(LogError):
        parse_header(json.dumps(frames[0] | change))


@pytest.mark.parametrize(
    "change",
    [{"seq": -1}, {"seq": 1.5}, {"gyro": None}, {"rtk": [1, 2]}, {"radar": [[1, 2]]}, {"radar": [[-1, 0, 0]]}]
    + [{"radar": None}, {"radar": [[1, 2, "x"]]}, {"camera": [[1, 0], [1, 0.1]]}, {"camera": [[1.5, 0]]}]
    + [{"radar": [[1, 0, 0]] * 5001}, {"gyro": float("nan")}, {"t": float("inf")}],
)
def test_bad_frames(frames, change):
    with pytest.raises(LogError):
        parse_frame(json.dumps(frames[1] | change))


def test_settings_are_checked_and_survive_a_file(tmp_path):
    for wrong in (
        {"rtk_cm": 0},
        {"rtk_cm": "1"},
        {"vote_min": 2.5},
        {"nope": 1},
        {"rtk_cm": float("nan")},
        {"rtk_cm": True},
    ):
        with pytest.raises(ConfigError):
            Config.from_mapping(wrong)
    cfg = dataclasses.replace(Config(), rtk_cm=2, solve_every=7)
    (tmp_path / "s.toml").write_text(cfg.to_toml())
    assert Config.load(tmp_path / "s.toml") == cfg


def test_steady_speed_drops_a_single_jump():
    v = np.array([7.0, 7.1, 12.0, 7.2, 7.3])
    assert steady_speed(v, 0.5).max() < 7.5
    assert (steady_speed(v[[0, 1, 3, 4]], 0.5) == v[[0, 1, 3, 4]]).all()
