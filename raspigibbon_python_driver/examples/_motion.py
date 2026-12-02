"""Position feedback and torque handling shared by the motion examples."""

from contextlib import contextmanager, ExitStack
import math
import time

from .. import JointConfig, RaspiGibbonError


def bounded_angle(joint: JointConfig, angle: float) -> float:
    """Limit a joint angle by both calibration and the servo's command range."""
    travel = math.radians(150)
    center = -joint.direction * joint.zero_rad
    low = max(joint.min_rad, center - travel)
    high = min(joint.max_rad, center + travel)
    if low > high:
        raise ValueError(f"ID {joint.servo_id}: no usable range after calibration")
    return min(high, max(low, angle))


@contextmanager
def hold_current_pose(arm):
    joints = arm.config.joints
    measured = arm.read_joint_states()
    # Replace stale servo targets with the current pose before enabling torque.
    hold = {name: bounded_angle(joints[name], angle) for name, angle in measured.items()}
    arm.move_joints(hold, duration_s=2.0)
    with ExitStack() as cleanup:
        for name in joints:
            cleanup.callback(arm.set_torque, name, False)
            arm.set_torque(name, True)
        yield hold.copy()


def move_and_wait(arm, targets, expected, *, grip_shortfall_deg=2.0):
    """Confirm the whole pose before sending the next movement."""
    current = arm.read_joint_states()
    distance = max(abs(math.degrees(angle - current[name])) for name, angle in targets.items())
    duration = max(1.0, distance / 15.0)
    arm.move_joints(targets, duration_s=duration)
    expected.update(targets)
    end_of_move = time.monotonic() + duration
    deadline = end_of_move + 2.0
    while True:
        measured = arm.read_joint_states()
        errors = {name: math.degrees(measured[name] - goal) for name, goal in expected.items()}
        missed = {name: error for name, error in errors.items() if not abs(error) <= 2.0}
        if not missed:
            return
        now = time.monotonic()
        # A held object can stop the fingers just short of their closing target.
        # Allow this only after the commanded move has had time to finish.
        if now >= end_of_move and -grip_shortfall_deg <= missed.get("joint5", 0) < -2.0:
            del missed["joint5"]
            if not missed:
                return
        if now >= deadline:
            name = max(missed, key=lambda key: abs(missed[key]))
            raise RaspiGibbonError(f"{name}: missed target by {missed[name]:+.1f} degrees")
        time.sleep(0.1)
