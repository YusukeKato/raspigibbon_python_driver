"""Home the Gibbon, sweep one joint at a time, and return to the home pose."""

import argparse
import math

from .. import GibbonConfig, RaspiGibbon
from ..hal.mock import MockBackend
from ._motion import bounded_angle, hold_current_pose, move_and_wait


def run(arm: RaspiGibbon) -> None:
    joints = arm.config.joints
    home = {name: bounded_angle(joint, 0.0) for name, joint in joints.items()}
    with hold_current_pose(arm) as expected:
        print("Moving to home pose", flush=True)
        move_and_wait(arm, home, expected)
        for name, joint in joints.items():
            # For the gripper, zero is the closed end of the sample motion.
            waypoints = (-45, 0) if name == "joint5" else (45, -45, 0)
            for degrees in waypoints:
                angle = bounded_angle(joint, math.radians(degrees))
                if angle == expected[name]:
                    continue
                print(f"{name} -> {math.degrees(angle):+.1f} deg", flush=True)
                move_and_wait(arm, {name: angle}, expected)
        print("Home pose confirmed", flush=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", help="move the physical robot (default: mock)")
    parser.add_argument("--config", metavar="FILE", help="load port and joint calibration from TOML")
    args = parser.parse_args(argv)
    config = GibbonConfig.from_toml(args.config) if args.config else GibbonConfig()
    with RaspiGibbon(config, None if args.hardware else MockBackend()) as arm:
        run(arm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
