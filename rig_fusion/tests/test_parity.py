"""The program must give the same answers as radar_odometry.js, whose accuracy was measured in simulation."""

import gzip
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from rig_fusion.config import Config
from rig_fusion.frames import parse_frame, parse_header
from rig_fusion.fusion import Fusion

ROOT = Path(__file__).resolve().parents[2]
EXPORTER = ROOT / "simulations/radar_odometry/export_log.js"
DEMO = Path(__file__).resolve().parents[1] / "src/rig_fusion/data/truck.jsonl.gz"


def drive(lines, cfg=None):
    fusion = Fusion(parse_header(lines[0]), cfg or Config())
    live = [fusion.add(parse_frame(line)).pose for line in lines[1:]]
    fusion.finish()
    return fusion, np.array(live)


def same(fusion, live, ref):
    assert np.abs(fusion.path - ref["path"]).max() < 1e-6
    assert np.abs(live - ref["live"]).max() < 1e-6
    assert np.allclose(fusion.hidden, [ref["bias"], ref["camera_delay"], ref["rtk_delay"]], rtol=0, atol=1e-7)


def test_truck_scene_matches_the_simulator():
    lines = gzip.decompress(DEMO.read_bytes()).decode().splitlines()
    same(*drive(lines), json.loads(Path(__file__).with_name("truck.reference.json").read_text()))


@pytest.mark.skipif(not shutil.which("node") or not EXPORTER.exists(), reason="needs Node.js and the simulator")
@pytest.mark.parametrize(
    "name, seed, extra",
    [("loop", 1, {}), ("loop", 2, {"view": "fog", "rtkDelay": 0.05}), ("truck", 5, {"view": "dark"})],
)
def test_other_scenes_match_the_simulator(tmp_path, name, seed, extra):
    subprocess.run(["node", EXPORTER, name, str(seed), tmp_path, json.dumps(extra)], check=True, timeout=120)
    camera = {"fog": 0.25, "dark": 0.3}.get(extra.get("view"), 0.1)
    same(
        *drive((tmp_path / "drive.jsonl").read_text().splitlines(), Config(camera_deg=camera)),
        json.loads((tmp_path / "reference.json").read_text()),
    )
