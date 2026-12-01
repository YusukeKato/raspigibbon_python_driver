"""Move a 40 mm table tennis ball between two points on the base's floor plane."""

import argparse
import math

from .. import GibbonConfig, RaspiGibbon
from ..hal.mock import MockBackend
from ._motion import bounded_angle, hold_current_pose, move_and_wait

CARRY_DEG = (-32.7, -60.7, -56.6)
BALL_GRIP_DEG = -26
DEFAULT_LOWER_MM = 35.0  # A 30 mm drop left about 10 mm of clearance on the test arm.


def floor_pose_deg(lower_mm):
    """Lower the original grasp vertically while keeping its reach and pitch."""
    if not math.isfinite(lower_mm) or lower_mm < 0:
        raise ValueError("lowering distance must be a finite, nonnegative number")
    # Solve for the wrist in the rear-facing plane. Both arm links are 80.55 mm.
    pitch = math.radians(150)
    wrist_reach = 160 - 72.2 * math.sin(pitch)
    wrist_height = 20 - lower_mm - 59.55 - 72.2 * math.cos(pitch)  # Relative to shoulder.
    half_span = math.hypot(wrist_reach, wrist_height) / (2 * 80.55)
    if half_span > 1:
        raise ValueError("lowering distance exceeds arm reach")
    elbow = 2 * math.acos(half_span)
    shoulder = math.atan2(wrist_reach, wrist_height) - elbow / 2
    wrist = pitch - shoulder - elbow
    return tuple(round(-math.degrees(a), 1) for a in (shoulder, elbow, wrist))


FLOOR_DEG = floor_pose_deg(DEFAULT_LOWER_MM)


def arm_pose(angles_deg):
    """Shoulder, elbow and wrist targets in driver units."""
    return dict(zip(("joint2", "joint3", "joint4"), map(math.radians, angles_deg), strict=True))


def run(arm, *, pick_deg=FLOOR_DEG, carry_deg=CARRY_DEG, place_deg=None,
        open_deg=-45, grip_deg=BALL_GRIP_DEG, turn_deg=90):
    pick = arm_pose(pick_deg)
    carry = arm_pose(carry_deg)
    place = pick if place_deg is None else arm_pose(place_deg)
    hand_open = {"joint5": math.radians(open_deg)}
    grip = {"joint5": math.radians(grip_deg)}
    if turn_deg not in (90, -90):
        raise ValueError("base turn must be +90 or -90 degrees")
    if open_deg >= grip_deg:
        raise ValueError("the open angle must be smaller than the grip angle")
    if carry == pick or carry == place:
        raise ValueError("use a raised carry pose distinct from the pick and place poses")

    home_steps = [
        ("Straighten arm", arm_pose((0, 0, 0))),
        ("Face forward and close gripper at home", {"joint1": 0.0, "joint5": 0.0}),
    ]
    steps = [
        *home_steps,
        ("Open gripper", hand_open),
        ("Approach above pickup point", carry),
        ("Lower to pickup point", pick),
        ("Grasp", grip),
        ("Lift object", carry),
        ("Turn base with object raised", {"joint1": math.radians(turn_deg)}),
        ("Lower to placement point", place),
        ("Release object", hand_open),
        ("Lift clear", carry),
        *home_steps,
    ]
    # Reject an unreachable placement before picking up the object.
    for label, targets in steps:
        for name, angle in targets.items():
            if not math.isfinite(angle) or bounded_angle(arm.config.joints[name], angle) != angle:
                raise ValueError(f"{label}: {name} target outside configured range")

    with hold_current_pose(arm) as expected:
        for label, targets in steps:
            print(label, flush=True)
            move_and_wait(arm, targets, expected)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", help="move the robot (default: mock)")
    parser.add_argument("--config", metavar="FILE", help="driver calibration TOML")
    axes = dict(nargs=3, type=float, metavar=("SHOULDER", "ELBOW", "WRIST"))
    pick = parser.add_mutually_exclusive_group()
    pick.add_argument("--pick-deg", **axes, help="arm angles at floor pickup")
    pick.add_argument("--lower-mm", type=float, default=DEFAULT_LOWER_MM,
                      help="lower pickup from its original model height (default: %(default)s mm)")
    parser.add_argument("--carry-deg", **axes, default=CARRY_DEG, help="raised travel pose")
    place = parser.add_mutually_exclusive_group()
    place.add_argument("--place-deg", **axes, help="arm angles at placement (default: pickup pose)")
    place.add_argument("--place-lower-mm", type=float, help="separate lowering distance for placement")
    parser.add_argument("--open-deg", type=float, default=-45, help="gripper angle when open")
    parser.add_argument("--grip-deg", type=float, default=BALL_GRIP_DEG, help="gripper angle around the ball")
    parser.add_argument("--turn-deg", type=int, choices=(90, -90), default=90)
    args = parser.parse_args(argv)
    try:
        pick_deg = args.pick_deg if args.pick_deg is not None else floor_pose_deg(args.lower_mm)
        place_deg = args.place_deg if args.place_lower_mm is None else floor_pose_deg(args.place_lower_mm)
    except ValueError as exc:
        parser.error(str(exc))
    config = GibbonConfig.from_toml(args.config) if args.config else GibbonConfig()
    with RaspiGibbon(config, None if args.hardware else MockBackend()) as arm:
        run(arm, pick_deg=pick_deg, carry_deg=args.carry_deg, place_deg=place_deg,
            open_deg=args.open_deg, grip_deg=args.grip_deg, turn_deg=args.turn_deg)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
