"""Exercise pyserial over a local pseudo-terminal, with no physical devices."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import math
import os
import pty
import select
import time

import pytest

from raspigibbon_python_driver import BusError, GibbonConfig, RaspiGibbon
from raspigibbon_python_driver.tools.cli import main


@contextmanager
def pseudo_bus(timeout=1.0):
    master, slave = pty.openpty()
    try:
        yield master, GibbonConfig(port=os.ttyname(slave), timeout_s=timeout)
    finally:
        os.close(slave)
        os.close(master)


def receive(fd, size):
    data = bytearray()
    while len(data) < size:
        readable, _, _ = select.select([fd], [], [], 2)
        assert readable, f"timed out waiting for {size} bytes"
        data.extend(os.read(fd, size - len(data)))
    return bytes(data)


def test_wire_transactions_and_exclusion():
    with pseudo_bus() as (master, config), RaspiGibbon(config) as robot:
        with pytest.raises(BusError):
            RaspiGibbon(config).open()

        def emulate():
            assert receive(master, 8) == bytes.fromhex("FA AF 01 0F 2A 02 00 26")
            os.write(master, bytes.fromhex("FD DF 01 00"))
            time.sleep(0.01)
            os.write(master, bytes.fromhex("2A 02 01 84 03 AF"))
            assert receive(master, 9) == bytes.fromhex("FA AF 01 00 24 01 01 01 24")
            assert receive(master, 12) == bytes.fromhex("FA AF 01 00 1E 04 01 84 03 F4 01 68")

        with ThreadPoolExecutor(1) as worker:
            result = worker.submit(emulate)
            assert robot.read_position("joint1") == pytest.approx(math.pi / 2)
            robot.set_torque("joint1", True)
            robot.move_joints({"joint1": math.pi / 2}, 5)
            result.result()


def test_probe_continues_after_missing_id(tmp_path, capsys):
    with pseudo_bus(0.15) as (master, config):
        path = tmp_path / "config.toml"
        path.write_text(f'port = "{config.port}"\ntimeout_s = 0.15\n')

        def emulate():
            for servo_id in range(1, 6):
                packet = receive(master, 8)
                assert packet[2:7] == bytes([servo_id, 15, 0, 2, 0])
                if servo_id == 4:
                    continue
                model_lo = 0x30 if servo_id == 2 else 0x40
                checksum = servo_id ^ 2 ^ 1 ^ model_lo ^ 0x30
                os.write(master, bytes([253, 223, servo_id, 0, 0, 2, 1, model_lo, 0x30, checksum]))

        with ThreadPoolExecutor(1) as worker:
            result = worker.submit(emulate)
            assert main(["probe", "--config", str(path)]) == 1
            result.result()
        output = capsys.readouterr()
        assert "ID 4: reply timeout" in output.err
        assert "joint5 (ID 5): RS304MD" in output.out
