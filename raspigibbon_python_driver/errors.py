"""Exceptions shared by the public API and the CLI."""


class RaspiGibbonError(Exception):
    """A robot operation could not be completed."""


class BusError(RaspiGibbonError):
    """The port is unavailable or a transfer failed."""


class ServoError(RaspiGibbonError):
    """An individual servo timed out or returned invalid data."""

    def __init__(self, servo_id: int, reason: str):
        self.servo_id = servo_id
        super().__init__(f"ID {servo_id}: {reason}")
