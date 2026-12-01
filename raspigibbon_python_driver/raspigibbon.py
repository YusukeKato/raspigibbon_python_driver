"""ROS-independent interface to the four arm joints and gripper."""

import math
import struct
from threading import RLock
from typing import Mapping

from . import protocol
from .config import GibbonConfig, finite
from .errors import BusError, ServoError
from .hal import Backend
from .hal.serial import SerialBackend


class RaspiGibbon:
    def __init__(self, config: GibbonConfig | None = None, backend: Backend | None = None):
        self.config = config if config is not None else GibbonConfig()
        self._backend = backend if backend is not None else SerialBackend()
        self._lock = RLock()
        self._opened = False

    def open(self) -> None:
        with self._lock:
            if not self._opened:
                self._backend.open(self.config)
                self._opened = True

    def close(self) -> None:
        """Release the port. Torque is changed only by set_torque()."""
        with self._lock:
            if self._opened:
                self._backend.close()
                self._opened = False

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()

    def _require_open(self):
        if not self._opened:
            raise BusError("Gibbon is closed")

    def _joint(self, name):
        if name not in self.config.joints:
            raise ValueError(f"unknown joint: {name}")
        return self.config.joints[name]

    def _read_word(self, servo_id, address, *, signed=False):
        with self._lock:
            self._require_open()
            data = self._backend.read(servo_id, address, 2)
            return int.from_bytes(data, "little", signed=signed)

    def read_model(self, name: str) -> str:
        joint = self._joint(name)
        model = self._read_word(joint.servo_id, protocol.MODEL)
        return protocol.MODEL_NAMES.get(model, f"unknown (0x{model:04x})")

    def read_position(self, name: str) -> float:
        joint = self._joint(name)
        raw = self._read_word(joint.servo_id, protocol.PRESENT_POSITION, signed=True)
        if raw == 5555:
            raise ServoError(joint.servo_id, "position unknown (sensor dead zone)")
        if not -1600 <= raw <= 1600:
            raise ServoError(joint.servo_id, f"invalid raw position {raw}")
        return joint.direction * (math.radians(raw / 10) - joint.zero_rad)

    def read_joint_states(self) -> dict[str, float]:
        """Return measured joint angles in radians, sampled in bus order."""
        with self._lock:
            return {name: self.read_position(name) for name in self.config.joints}

    def set_torque(self, name: str, enabled: bool) -> None:
        joint = self._joint(name)
        if type(enabled) is not bool:
            raise ValueError("enabled must be True or False")
        with self._lock:
            self._require_open()
            self._backend.write(protocol.TORQUE, {joint.servo_id: bytes([enabled])})

    def move_joints(self, positions: Mapping[str, float], duration_s: float) -> None:
        """Send one timed position command; return without waiting for arrival."""
        if not positions:
            raise ValueError("at least one joint is required")
        if not finite(duration_s) or not 0 <= duration_s <= 163.83:
            raise ValueError("duration_s must be between 0 and 163.83 seconds")
        ticks = round(duration_s * 100)
        if duration_s > 0 and ticks == 0:
            raise ValueError("duration rounds to zero (maximum-speed command)")
        values = {}
        for name, angle in positions.items():
            joint = self._joint(name)
            if not finite(angle) or not joint.min_rad <= angle <= joint.max_rad:
                raise ValueError(f"{name}: target outside joint limits")
            servo_angle = joint.zero_rad + joint.direction * angle
            if abs(servo_angle) > math.radians(150):
                raise ValueError(f"{name}: target outside servo range")
            raw = round(math.degrees(servo_angle) * 10)
            values[joint.servo_id] = struct.pack("<hH", raw, ticks)
        with self._lock:
            self._require_open()
            self._backend.write(protocol.GOAL_POSITION, values)
