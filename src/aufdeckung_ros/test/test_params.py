"""Launch-argument parameter overrides must arrive with the type ROS 2 expects (no ROS needed)."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aufdeckung_ros.params import parse_param_overrides


def test_types_follow_the_text():
    got = parse_param_overrides("mapping.gyr_cov_input=0.0001, init_map_size=10,use_imu_as_input=true,"
                                "mapping.acc_cov_input=1e-2,common.lid_topic=/x")
    assert got == {"mapping.gyr_cov_input": 0.0001, "init_map_size": 10, "use_imu_as_input": True,
                   "mapping.acc_cov_input": 0.01, "common.lid_topic": "/x"}
    assert isinstance(got["init_map_size"], int) and isinstance(got["mapping.acc_cov_input"], float)


def test_empty_gives_nothing_and_junk_is_refused():
    assert parse_param_overrides("") == {}
    assert parse_param_overrides(" , ") == {}
    with pytest.raises(ValueError):
        parse_param_overrides("mapping.gyr_cov_input")
