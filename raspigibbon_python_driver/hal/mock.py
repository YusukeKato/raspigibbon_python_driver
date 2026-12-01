"""In-memory servos for development. Simulates end positions, not dynamics."""

from .. import protocol
from ..config import GibbonConfig
from ..errors import ServoError


class MockBackend:
    def __init__(self):
        self.registers: dict[int, bytearray] = {}

    def open(self, config: GibbonConfig) -> None:
        if self.registers:
            return
        for name, joint in config.joints.items():
            registers = bytearray(60)
            model = 0x3030 if name == "joint2" else 0x3040
            registers[:2] = model.to_bytes(2, "little")
            self.registers[joint.servo_id] = registers

    def close(self) -> None:
        pass

    def read(self, servo_id: int, address: int, size: int) -> bytes:
        if servo_id not in self.registers:
            raise ServoError(servo_id, "reply timeout")
        return bytes(self.registers[servo_id][address:address + size])

    def write(self, address: int, values: dict[int, bytes]) -> None:
        for servo_id, data in values.items():
            # Like a no-reply write on the physical bus, a missing ID stays silent.
            registers = self.registers.get(servo_id)
            if registers is None:
                continue
            registers[address:address + len(data)] = data
            if address == protocol.GOAL_POSITION and registers[protocol.TORQUE]:
                start = protocol.PRESENT_POSITION
                registers[start:start + 2] = data[:2]
