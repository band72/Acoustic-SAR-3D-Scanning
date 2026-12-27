"""The live log: steps, results, warnings and errors in order, readable while a job runs."""

import threading
import time

from radar_sar_suite import log, server
from test_checks import web  # noqa: F401 (a fixture)

SMALL = {"scene": "reflectors", "length_m": 0.3, "step_mm": 3}


def kinds(lines):
    return [q["kind"] for q in lines]


def test_a_job_is_logged_from_start_to_finish(web):
    begin = server.SUITE.log.next - 1
    web("/api/simulate", SMALL)
    web("/api/image", {"x0": -0.5, "x1": 0.5, "r0": 3.5, "r1": 4.5})
    lines = server.SUITE.log.after(begin)
    assert kinds(lines)[0] == "start" and kinds(lines).count("done") == 2 and "step" in kinds(lines)
    found = [q["text"] for q in lines if q["kind"] == "result"]
    assert "101 frames" in found[0] and any(t.startswith("Target 1: x ") for t in found)
    assert [q["id"] for q in lines] == list(range(begin + 1, begin + 1 + len(lines)))


def test_errors_are_logged_and_quiet_actions_are_not(web):
    begin = server.SUITE.log.next - 1
    web("/api/status", {})
    web("/api/plan", {"length_m": 1, "speed_mm_s": 20, "frame_ms": 50, "chirps": 4, "distance_m": 4, "angle_deg": 30})
    assert server.SUITE.log.after(begin) == []
    assert web("/api/walk", {"length_m": 500})[0] == 400
    lines = server.SUITE.log.after(begin)
    assert kinds(lines) == ["start", "error"] and "2 to 15 m" in lines[1]["text"]


def test_the_log_can_be_read_while_a_job_runs(web):
    begin, seen = server.SUITE.log.next - 1, []
    job = threading.Thread(target=web, args=("/api/walk", {"length_m": 2, "speed_m_s": 1.5, "focus": True}))
    job.start()
    while job.is_alive():
        seen.append(web(f"/api/log?after={begin}")[1]["lines"])
        time.sleep(0.05)
    pieces = [sum(q["text"].startswith("Piece ") for q in s) for s in seen]
    assert any(0 < n < 5 for n in pieces), pieces  # partial results before the end
    assert web("/api/log?after=nonsense")[1]["last"] >= begin


def test_only_the_newest_lines_are_kept():
    many = log.Log(size=5)
    for i in range(9):
        many.add("step", str(i))
    assert [q["text"] for q in many.after(0)] == ["4", "5", "6", "7", "8"] and many.after(8) == [many.lines[-1]]
