"""Exclusive POSIX serial access to the USB bridge on the Gibbon board."""

from .. import protocol
from ..config import GibbonConfig
from ..errors import BusError


class SerialBackend:
    def __init__(self):
        self._port = None

    def open(self, config: GibbonConfig) -> None:
        import serial

        try:
            self._port = serial.Serial(
                config.port, baudrate=115200, timeout=config.timeout_s,
                write_timeout=config.timeout_s, exclusive=True,
            )
        except OSError as exc:
            raise BusError(f"cannot open {config.port}: {exc}") from exc

    def close(self) -> None:
        if self._port is not None:
            self._port.close()
            self._port = None

    def _send(self, packet: bytes) -> None:
        if self._port.write(packet) != len(packet):
            raise BusError("incomplete serial write")

    def read(self, servo_id: int, address: int, size: int) -> bytes:
        try:
            self._port.reset_input_buffer()
            self._send(protocol.read_request(servo_id, address, size))
            packet = self._port.read(8 + size)
        except OSError as exc:
            raise BusError(f"serial read for ID {servo_id}: {exc}") from exc
        return protocol.read_reply(packet, servo_id, address, size)

    def write(self, address: int, values: dict[int, bytes]) -> None:
        try:
            self._send(protocol.write_request(address, values))
        except OSError as exc:
            raise BusError(f"serial write failed: {exc}") from exc
