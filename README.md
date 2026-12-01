# raspigibbon_python_driver

Standalone Python driver for the four arm joints and gripper of the RT RasPiGibbon.

## Environment

- Raspberry Pi 3B with RasPiGibbon
- Ubuntu 26.04 (arm64)
- Python 3.11 or later

## Install

```bash
sudo apt update
sudo apt install python3-serial
```

## Standalone usage

Run from the repository root.

```bash
python3 -m raspigibbon_python_driver.tools.cli state --mock
python3 -m raspigibbon_python_driver.tools.cli state         # Read angles from /dev/ttyUSB0
python3 -m raspigibbon_python_driver.examples.pick_and_place  # Mock motion
```

## Test

```bash
sudo apt install python3-pytest
python3 -m pytest -q
```

With the robot connected and read/write access to `/dev/ttyUSB0`, run the read-only hardware test.

```bash
RASPIGIBBON_HARDWARE_TEST=1 RASPIGIBBON_CONFIG=config/gibbon.toml python3 -m pytest -q -m hardware
```

## Optional ROS 2 Lyrical integration

Place this repository in `~/ros2_ws/src/` and enable the ROS 2 apt repository. [Ubuntu setup guide](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt update
sudo apt install ros-lyrical-ros-base ros-dev-tools
source /opt/ros/lyrical/setup.bash
cd ~/ros2_ws
colcon build --packages-select raspigibbon_python_driver
source install/setup.bash
ros2 run raspigibbon_python_driver raspigibbon state --mock
ros2 run raspigibbon_python_driver raspigibbon state  # Read hardware joint angles
```
