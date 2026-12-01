"""Futaba RS303MR/RS304MD TTL packets; addresses are byte offsets."""

from functools import reduce
from operator import xor

from .errors import ServoError

MODEL = 0x00
GOAL_POSITION = 0x1E
TORQUE = 0x24
PRESENT_POSITION = 0x2A
MODEL_NAMES = {0x3030: "RS303MR", 0x3040: "RS304MD"}


def _command(body: bytes) -> bytes:
    return b"\xfa\xaf" + body + bytes([reduce(xor, body)])


def read_request(servo_id: int, address: int, size: int) -> bytes:
    return _command(bytes([servo_id, 0x0F, address, size, 0]))


def write_request(address: int, values: dict[int, bytes]) -> bytes:
    """Use a short packet for one servo and a single long packet for a group."""
    if not values:
        raise ValueError("at least one servo is required")
    first_id, first_data = next(iter(values.items()))
    width = len(first_data)
    if len(values) == 1:
        return _command(bytes([first_id, 0, address, width, 1]) + first_data)
    body = bytearray([0, 0, address, width + 1, len(values)])
    for servo_id, data in values.items():
        if len(data) != width:
            raise ValueError("inconsistent register widths")
        body.append(servo_id)
        body.extend(data)
    return _command(bytes(body))


def read_reply(packet: bytes, servo_id: int, address: int, size: int) -> bytes:
    if len(packet) != 8 + size:
        raise ServoError(servo_id, f"reply timeout ({len(packet)}/{8 + size} bytes)")
    if packet[:2] != b"\xfd\xdf" or packet[2] != servo_id:
        raise ServoError(servo_id, "unexpected reply header or servo ID")
    if reduce(xor, packet[2:]) != 0:
        raise ServoError(servo_id, "invalid reply checksum")
    if packet[3]:
        raise ServoError(servo_id, f"servo status flags 0x{packet[3]:02x}")
    if packet[4:7] != bytes([address, size, 1]):
        raise ServoError(servo_id, "unexpected reply address, width or count")
    return packet[7:-1]
