"""Read-only diagnostics for a Gibbon board or the in-memory backend."""

import argparse
from dataclasses import replace
import sys

from .. import GibbonConfig, RaspiGibbon, RaspiGibbonError, ServoError
from ..hal.mock import MockBackend


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("check", "probe", "state"))
    parser.add_argument("--mock", action="store_true", help="use simulated servos")
    parser.add_argument("--config", metavar="FILE", help="load TOML calibration")
    parser.add_argument("--port", help="override the configured serial device")
    args = parser.parse_args(argv)

    try:
        config = GibbonConfig.from_toml(args.config) if args.config else GibbonConfig()
        if args.port is not None:
            config = replace(config, port=args.port)
        backend = MockBackend() if args.mock else None
        with RaspiGibbon(config, backend) as robot:
            if args.command == "check":
                port = "mock" if args.mock else config.port
                print(f"OK: {port} opened")
                return 0
            success = True
            for name, joint in config.joints.items():
                label = f"{name} (ID {joint.servo_id})"
                try:
                    if args.command == "probe":
                        value = robot.read_model(name)
                    else:
                        value = f"{robot.read_position(name):.6f} rad"
                    print(f"{label}: {value}")
                except ServoError as exc:
                    print(f"{label}: {exc}", file=sys.stderr)
                    success = False
            return 0 if success else 1
    except (RaspiGibbonError, OSError, ImportError, ValueError, TypeError) as exc:
        print(f"raspigibbon: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
