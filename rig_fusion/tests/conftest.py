"""Load the package before numpy, so its thread settings apply."""

import gzip
import json

import pytest

import rig_fusion  # noqa: F401
from rig_fusion.session import find_drive


def pytest_addoption(parser):
    parser.addoption("--pictures", metavar="FOLDER", help="save a picture of every screen that test_layouts.py visits")


@pytest.fixture(scope="session")
def demo_lines():
    return gzip.decompress(find_drive("demo")[0].read_bytes()).decode().splitlines()


@pytest.fixture
def frames(demo_lines):
    """The demo's frames as dictionaries that a test may change."""
    return [json.loads(line) for line in demo_lines]


@pytest.fixture(scope="session")
def sensor_drive(tmp_path_factory):
    """A simulated raw recording of ten seconds without faults. Tests only read it."""
    pytest.importorskip("cv2")
    from rig_sensors.settings import Settings
    from rig_sensors.simulate import simulate

    folder = tmp_path_factory.mktemp("raw") / "drive"
    simulate(folder, Settings(), 10)
    return folder
