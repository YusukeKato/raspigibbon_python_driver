from dataclasses import replace
import math
from unittest.mock import patch

import pytest

from raspigibbon_python_driver import GibbonConfig, RaspiGibbon, RaspiGibbonError
from raspigibbon_python_driver.examples import _motion, joint_sweep
from raspigibbon_python_driver.hal.mock import MockBackend
from raspigibbon_python_driver.protocol import PRESENT_POSITION, TORQUE


def test_sweep_from_nonzero_pose():
    bus = MockBackend()
    with RaspiGibbon(backend=bus) as arm:
        for registers in bus.registers.values():
            registers[PRESENT_POSITION:PRESENT_POSITION + 2] = (-100).to_bytes(2, "little", signed=True)
        with patch.object(arm, "move_joints", wraps=arm.move_joints) as move:
            joint_sweep.run(arm)
        targets = [call.args[0] for call in move.call_args_list]
        names = list(arm.config.joints)
        assert targets[0] == dict.fromkeys(names, math.radians(-10))
        assert targets[1] == dict.fromkeys(names, 0.0)
        assert targets[2:] == [
            {name: math.radians(angle)}
            for name in names
            for angle in ((-45, 0) if name == "joint5" else (45, -45, 0))
        ]
        assert arm.read_joint_states() == dict.fromkeys(names, 0.0)
        assert all(reg[TORQUE] == 0 for reg in bus.registers.values())


def test_sweep_respects_custom_limits_and_home():
    config = GibbonConfig()
    joints = dict(config.joints)
    joints["joint4"] = replace(joints["joint4"], min_rad=math.radians(5), max_rad=math.radians(20))
    with RaspiGibbon(replace(config, joints=joints), MockBackend()) as arm:
        with patch.object(arm, "move_joints", wraps=arm.move_joints) as move:
            joint_sweep.run(arm)
        assert [call.args[0]["joint4"] for call in move.call_args_list
                if set(call.args[0]) == {"joint4"}] == [math.radians(20), math.radians(5)]
        assert arm.read_position("joint4") == pytest.approx(math.radians(5))


def test_stalled_servo_stops_sequence_and_releases_torque(monkeypatch):
    bus = MockBackend()
    with RaspiGibbon(backend=bus) as arm:
        monkeypatch.setattr(arm, "read_joint_states", lambda: dict.fromkeys(arm.config.joints, 0.0))
        with patch.object(_motion.time, "monotonic", side_effect=[0.0, 0.0, 10.0]):
            with pytest.raises(RaspiGibbonError, match="joint1"):
                joint_sweep.run(arm)
        assert all(reg[TORQUE] == 0 for reg in bus.registers.values())
