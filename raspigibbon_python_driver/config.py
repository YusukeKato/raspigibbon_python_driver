"""Calibration and USB port selection for a five-servo Gibbon."""

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
import tomllib
from types import MappingProxyType
from typing import Mapping


def finite(value: float) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


@dataclass(frozen=True)
class JointConfig:
    servo_id: int
    min_rad: float
    max_rad: float
    direction: int = 1
    zero_rad: float = 0.0  # Servo angle corresponding to joint angle zero.

    def __post_init__(self):
        if type(self.servo_id) is not int or not 1 <= self.servo_id <= 127:
            raise ValueError("servo_id must be an integer from 1 to 127")
        if type(self.direction) is not int or self.direction not in (-1, 1):
            raise ValueError("direction must be -1 or 1")
        if not all(map(finite, (self.zero_rad, self.min_rad, self.max_rad))):
            raise ValueError("joint angles must be finite numbers")
        if self.min_rad >= self.max_rad:
            raise ValueError("min_rad must be less than max_rad")


def standard_joints() -> dict[str, JointConfig]:
    # Nominal joint-space limits from the original Gibbon URDF.
    limits = [(-2.52, 2.52)] * 3 + [(-1.99, 1.99), (-1.92, 0.05)]
    return {f"joint{i}": JointConfig(i, lo, hi)
            for i, (lo, hi) in enumerate(limits, 1)}


@dataclass(frozen=True)
class GibbonConfig:
    port: str = "/dev/ttyUSB0"
    timeout_s: float = 0.25
    joints: Mapping[str, JointConfig] = field(default_factory=standard_joints)

    def __post_init__(self):
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("port must be a device path")
        if not finite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("timeout_s must be positive and finite")
        if self.joints.keys() != standard_joints().keys():
            raise ValueError("expected joint1 through joint5")
        if len({j.servo_id for j in self.joints.values()}) != 5:
            raise ValueError("servo IDs must be unique")
        object.__setattr__(self, "joints", MappingProxyType(dict(self.joints)))

    @classmethod
    def from_toml(cls, path: str | Path):
        with open(path, "rb") as stream:
            settings = tomllib.load(stream)
        overrides = settings.pop("joints", {})
        joints = standard_joints()
        if not isinstance(overrides, dict):
            raise ValueError("joints must be a TOML table")
        for name, values in overrides.items():
            if name not in joints or not isinstance(values, dict):
                raise ValueError(f"invalid joint configuration: {name}")
            joints[name] = replace(joints[name], **values)
        return cls(joints=joints, **settings)
