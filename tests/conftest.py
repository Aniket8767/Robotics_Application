"""Shared test fixtures. Tests run with plain pytest: no ROS, no broker needed."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from robotics_app.iodd_parser import load_iodd  # noqa: E402

IODD_PATH = ROOT / "iodd" / "TwoGrip-TG200-IODD1.1.xml"


@pytest.fixture(scope="session")
def device():
    return load_iodd(IODD_PATH)


class FakeClock:
    """A clock we can move forward by hand, so delay tests run instantly."""

    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


@pytest.fixture
def clock():
    return FakeClock()
