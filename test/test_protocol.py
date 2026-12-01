import pytest

from raspigibbon_python_driver import ServoError, protocol


def test_documented_packets():
    # RS303MR/RS304MD manual, sections on arbitrary reads, long packets and goal time.
    assert protocol.read_request(1, 42, 2) == bytes.fromhex("FA AF 01 0F 2A 02 00 26")
    assert protocol.write_request(30, {1: bytes.fromhex("84 03 F4 01")}) == bytes.fromhex(
        "FA AF 01 00 1E 04 01 84 03 F4 01 68")
    targets = {1: bytes.fromhex("64 00"), 2: bytes.fromhex("64 00"), 5: bytes.fromhex("F4 01")}
    assert protocol.write_request(30, targets) == bytes.fromhex(
        "FA AF 00 00 1E 03 03 01 64 00 02 64 00 05 F4 01 ED")
    assert protocol.write_request(36, {1: bytes([1])}) == bytes.fromhex("FA AF 01 00 24 01 01 01 24")


@pytest.mark.parametrize("hex_reply,reason", [
    ("", "timeout"),
    ("FD DF 01 00 2A 02 01 84", "timeout"),
    ("FA AF 01 00 2A 02 01 84 03 AF", "header"),
    ("FD DF 02 00 2A 02 01 84 03 AE", "ID"),
    ("FD DF 01 00 2A 02 01 84 03 00", "checksum"),
    ("FD DF 01 80 2A 02 01 84 03 2F", "flags"),
    ("FD DF 01 00 2B 02 01 84 03 AE", "address"),
])
def test_read_errors(hex_reply, reason):
    with pytest.raises(ServoError, match=reason):
        protocol.read_reply(bytes.fromhex(hex_reply), 1, 42, 2)


def test_valid_position_reply():
    packet = bytes.fromhex("FD DF 01 00 2A 02 01 84 03 AF")
    assert protocol.read_reply(packet, 1, 42, 2) == bytes.fromhex("84 03")
