"""Read-only, opt-in hardware identification and position test."""

import os

import pytest

from raspigibbon_python_driver import GibbonConfig, RaspiGibbon


@pytest.mark.hardware
@pytest.mark.skipif(os.getenv("RASPIGIBBON_HARDWARE_TEST") != "1",
                    reason="physical hardware test is opt-in")
def test_read_five_servos():
    config = GibbonConfig.from_toml(os.environ["RASPIGIBBON_CONFIG"])
    with RaspiGibbon(config) as robot:
        for name in config.joints:
            assert robot.read_model(name) == ("RS303MR" if name == "joint2" else "RS304MD")
        assert robot.read_joint_states().keys() == config.joints.keys()
