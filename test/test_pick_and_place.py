import math
from itertools import count
from unittest.mock import patch

import pytest

from raspigibbon_python_driver import RaspiGibbon, RaspiGibbonError
from raspigibbon_python_driver.examples import _motion, pick_and_place
from raspigibbon_python_driver.hal.mock import MockBackend
from raspigibbon_python_driver.protocol import TORQUE


@pytest.mark.parametrize("turn", [90, -90])
def test_carry_grasp_through_turn_and_release_at_destination(turn):
    bus = MockBackend()
    snapshots = []
    with RaspiGibbon(backend=bus) as arm:
        for name in ("joint1", "joint2", "joint5"):
            arm.set_torque(name, True)
        arm.move_joints({"joint1": math.radians(30), "joint2": math.radians(20),
                         "joint5": math.radians(-10)}, duration_s=1)

        def record_pose(*args, **kwargs):
            move_and_wait(*args, **kwargs)
            snapshots.append([round(math.degrees(arm.read_position(f"joint{i}")), 1)
                              for i in range(1, 6)])

        move_and_wait = pick_and_place.move_and_wait
        with patch.object(pick_and_place, "move_and_wait", side_effect=record_pose):
            pick_and_place.run(arm, turn_deg=turn)
        assert snapshots == [
            [30, 0, 0, 0, -10],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, -45],
            [0, *pick_and_place.CARRY_DEG, -45],
            [0, *pick_and_place.FLOOR_DEG, -45],
            [0, *pick_and_place.FLOOR_DEG, -16],
            [0, *pick_and_place.CARRY_DEG, -16],
            [turn, *pick_and_place.CARRY_DEG, -16],
            [turn, *pick_and_place.FLOOR_DEG, -16],
            [turn, *pick_and_place.FLOOR_DEG, -45],
            [turn, *pick_and_place.CARRY_DEG, -45],
            [turn, 0, 0, 0, -45],
            [0, 0, 0, 0, 0],
        ]
        assert all(reg[TORQUE] == 0 for reg in bus.registers.values())


@pytest.mark.parametrize(("gripper_deg", "arm_error_deg", "failed_joint"), [
    (-18.3, 0, None), (-21, 0, "joint5"), (-13, 0, "joint5"), (-18.3, 2.2, "joint2"),
])
def test_box_contact_during_grasp(monkeypatch, capsys, gripper_deg, arm_error_deg, failed_joint):
    bus = MockBackend()
    clock = count(step=0.25)
    monkeypatch.setattr(_motion.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(_motion.time, "sleep", lambda _: None)
    with RaspiGibbon(backend=bus) as arm:
        read_states = arm.read_joint_states

        def read_with_box():
            state = read_states()
            if math.isclose(state["joint5"], math.radians(-16)):
                state["joint5"] = math.radians(gripper_deg)
                state["joint2"] += math.radians(arm_error_deg)
            return state

        monkeypatch.setattr(arm, "read_joint_states", read_with_box)
        if failed_joint:
            with pytest.raises(RaspiGibbonError, match=failed_joint):
                pick_and_place.run(arm)
            assert "Lift object" not in capsys.readouterr().out
        else:
            pick_and_place.run(arm)
            assert "Release object" in capsys.readouterr().out
            assert all(angle == 0 for angle in arm.read_joint_states().values())
        assert all(reg[TORQUE] == 0 for reg in bus.registers.values())


@pytest.mark.parametrize(("angles", "height_mm"), [
    (pick_and_place.floor_pose_deg(0), 20), (pick_and_place.floor_pose_deg(30), -10),
    (pick_and_place.FLOOR_DEG, -15), (pick_and_place.CARRY_DEG, 60),
])
def test_reach_and_height_relative_to_original_model_floor(angles, height_mm):
    shoulder, elbow, wrist = angles
    pitch = tuple(map(math.radians, (shoulder, shoulder + elbow, shoulder + elbow + wrist)))
    # Shoulder height and arm links from the URDF; last length includes the grasp offset.
    links = (80.55, 80.55, 72.2)
    reach = sum(length * math.sin(p) for length, p in zip(links, pitch))
    height = 59.55 + sum(length * math.cos(p) for length, p in zip(links, pitch))
    assert reach == pytest.approx(-100, abs=0.5)  # Behind the rotation axis at base angle zero.
    assert height == pytest.approx(height_mm, abs=0.5)
    assert sum(angles) == pytest.approx(-150, abs=0.2)


@pytest.mark.parametrize("distance", [float("nan"), -1, 300])
def test_invalid_lowering_distance(distance):
    with pytest.raises(ValueError):
        pick_and_place.floor_pose_deg(distance)


@pytest.mark.parametrize("options", [
    {"place_deg": (180, 0, 0)}, {"pick_deg": (float("nan"), 0, 0)}, {"grip_deg": 20},
    {"grip_deg": -50}, {"carry_deg": pick_and_place.FLOOR_DEG}, {"turn_deg": 45},
])
def test_invalid_plan_does_not_write_to_servos(options):
    bus = MockBackend()
    with RaspiGibbon(backend=bus) as arm, patch.object(bus, "write") as write:
        with pytest.raises(ValueError):
            pick_and_place.run(arm, **options)
        write.assert_not_called()
