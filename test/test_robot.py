from dataclasses import replace
import math

import pytest

from raspigibbon_python_driver import BusError, GibbonConfig, RaspiGibbon, ServoError
from raspigibbon_python_driver.hal.mock import MockBackend
from raspigibbon_python_driver.tools.cli import main


def test_calibration_and_lifecycle(tmp_path):
    path = tmp_path / "robot.toml"
    path.write_text("[joints.joint4]\nservo_id=14\ndirection=-1\nzero_rad=0.2\n")
    config = GibbonConfig.from_toml(path)
    backend = MockBackend()
    robot = RaspiGibbon(config, backend)
    with robot:
        assert robot.read_model("joint2") == "RS303MR"
        assert robot.read_position("joint4") == pytest.approx(0.2)
        robot.set_torque("joint4", True)
        robot.move_joints({"joint4": -0.3, "joint1": 0.1}, 0.4)
        assert backend.registers[14][30:34] == bytes.fromhex("1e 01 28 00")
        assert robot.read_joint_states()["joint4"] == pytest.approx(-0.3, abs=0.001)
        assert robot.read_position("joint1") == 0.0  # torque disabled
    with pytest.raises(BusError):
        robot.read_position("joint4")
    with robot:
        assert backend.registers[14][36] == 1
        robot.set_torque("joint4", False)
        assert backend.registers[14][36] == 0


@pytest.mark.parametrize("targets,seconds", [
    ({"joint1": 1.0, "joint4": 2.0}, 1), ({"joint1": 1.0, "joint6": 0}, 1),
    ({"joint4": float("nan")}, 1), ({"joint5": 0.1}, 1),
    ({"joint4": 0}, 163.84), ({"joint4": 0}, 0.001), ({}, 0),
])
def test_reject_whole_move_before_sending(targets, seconds):
    backend = MockBackend()
    with RaspiGibbon(backend=backend) as robot:
        before = {i: bytes(reg) for i, reg in backend.registers.items()}
        with pytest.raises(ValueError):
            robot.move_joints(targets, seconds)
        assert backend.registers == before


def test_unknown_position_and_missing_id():
    backend = MockBackend()
    with RaspiGibbon(backend=backend) as robot:
        backend.registers[4][42:44] = (5555).to_bytes(2, "little")
        with pytest.raises(ServoError, match="ID 4: position unknown"):
            robot.read_position("joint4")
        del backend.registers[5]
        with pytest.raises(ServoError, match="ID 5: reply timeout"):
            robot.read_model("joint5")


def test_duplicate_ids():
    cfg = GibbonConfig()
    joints = dict(cfg.joints)
    joints["joint4"] = replace(joints["joint4"], servo_id=1)
    with pytest.raises(ValueError, match="unique"):
        replace(cfg, joints=joints)


@pytest.mark.parametrize("cmd,expected", [
    ("check", "mock opened"), ("probe", "joint2 (ID 2): RS303MR"),
    ("state", "joint4 (ID 4): 0.000000 rad"),
])
def test_mock_cli(cmd, expected, capsys):
    assert main([cmd, "--mock"]) == 0
    assert expected in capsys.readouterr().out
