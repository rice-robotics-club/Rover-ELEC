"""Unit tests pinning the radio and SPI protocol behaviour before refactoring."""

import pytest

from rover_link.command_pc_gateway import (
    COMMAND,
    CMD_DRIVE,
    CMD_ESTOP,
    DATA,
    DATA_ACK,
    MAX_FRAME,
    MessageDecoder as PcMessageDecoder,
    build_message as pc_build_message,
    cobs_decode as pc_cobs_decode,
    cobs_encode as pc_cobs_encode,
    crc16_spi_fujitsu as pc_crc16,
    to_byte as pc_to_byte,
)
from rover_link.master_spi import (
    CODE_DRIVE,
    HEADER,
    PAYLOAD_LEN,
    build_frame,
    crc16_spi_fujitsu as spi_crc16,
    to_byte as spi_to_byte,
)
from rover_link.rover_gateway import (
    MessageDecoder as RoverMessageDecoder,
    build_message as rover_build_message,
    cobs_decode as rover_cobs_decode,
    cobs_encode as rover_cobs_encode,
    crc16_spi_fujitsu as rover_crc16,
    from_byte,
)


def test_radio_verified_vector():
    payload = bytes([0x5F, 0xC0])  # drive right 0.75, left -0.5
    body = bytes([0x01, 0x07]) + payload
    expected_crc = 0x3AF9
    expected_msg = bytes.fromhex('0701075FC03AF900')

    assert pc_crc16(body) == expected_crc
    assert rover_crc16(body) == expected_crc
    assert spi_crc16(body) == expected_crc
    assert pc_build_message(kind=COMMAND, code=CMD_DRIVE, seq=7, payload=payload) == expected_msg
    assert rover_build_message(kind=COMMAND, code=CMD_DRIVE, seq=7, payload=payload) == expected_msg


def test_spi_verified_vector():
    payload = bytes([0x5F, 0xC0])
    expected_frame = bytes.fromhex('aa5501005fc00000f3bc')
    frame = build_frame(code=CODE_DRIVE, seq=0, payload=payload)
    assert frame == expected_frame
    assert frame[:2] == HEADER
    assert len(frame) == 2 + 1 + 1 + PAYLOAD_LEN + 2


def test_spi_build_frame_zero_pads_short_payload():
    frame = build_frame(code=0x01, seq=1, payload=b'\x0A')
    assert frame[4:8] == b'\x0A\x00\x00\x00'
    assert len(frame) == 10


def test_spi_build_frame_rejects_long_payload():
    with pytest.raises(ValueError):
        build_frame(code=0x01, seq=0, payload=b'\x01\x02\x03\x04\x05')


@pytest.mark.parametrize(
    'data',
    [
        b'',
        b'\x00',
        b'\x00\x00\x00',
        b'\x01\x02\x03',
        b'\x00\x01\x00\x02\x03\x00',
        bytes(range(1, 255)),              # exact 254-byte non-zero block
        bytes(range(1, 255)) + b'\x00\x01',  # 254-byte block followed by zero and tail
        bytes([0x01] * 255),               # spans two COBS blocks without a zero
    ],
)
def test_cobs_round_trip(data):
    encoded = pc_cobs_encode(data)
    assert b'\x00' not in encoded
    assert rover_cobs_encode(data) == encoded
    assert pc_cobs_decode(encoded) == data
    assert rover_cobs_decode(encoded) == data


def test_cobs_decode_invalid_returns_none():
    assert pc_cobs_decode(b'\x00') is None
    assert pc_cobs_decode(b'\x05\x01\x02') is None
    assert rover_cobs_decode(b'\x05\x01\x02') is None


@pytest.mark.parametrize('decoder_cls', [PcMessageDecoder, RoverMessageDecoder])
def test_decoder_valid_round_trip_and_split_delivery(decoder_cls):
    dec = decoder_cls()
    msg1 = pc_build_message(COMMAND, CMD_DRIVE, 7, bytes([0x5F, 0xC0]))
    msg2 = pc_build_message(DATA, DATA_ACK, 8, bytes([1]))

    # Split msg1 across two feed() calls
    split = len(msg1) // 2
    assert dec.feed(msg1[:split]) == []
    assert dec.feed(msg1[split:]) == [(COMMAND, CMD_DRIVE, 7, bytes([0x5F, 0xC0]))]

    # Empty delimiter and valid msg2 in one chunk
    assert dec.feed(b'\x00' + msg2) == [(DATA, DATA_ACK, 8, bytes([1]))]


@pytest.mark.parametrize('decoder_cls', [PcMessageDecoder, RoverMessageDecoder])
def test_decoder_drops_bad_frames_and_recovers(decoder_cls):
    dec = decoder_cls()
    good = pc_build_message(COMMAND, CMD_ESTOP, 42)

    # Bad CRC: flip a byte inside a valid COBS-encoded message body
    body = bytearray([0x01, 0x07, 0x5F, 0xC0])
    bad_crc_num = (pc_crc16(bytes(body)) ^ 0xFFFF)
    bad_crc_msg = pc_cobs_encode(bytes(body) + bad_crc_num.to_bytes(2, 'big')) + b'\x00'

    # Invalid COBS (code extends past end)
    bad_cobs = b'\x05\x01\x02\x00'

    # Too short (valid COBS of 3 bytes, less than type + seq + 2 CRC bytes)
    too_short = pc_cobs_encode(b'\x01\x02\x03') + b'\x00'

    out = dec.feed(bad_crc_msg + bad_cobs + too_short + good)
    assert out == [(COMMAND, CMD_ESTOP, 42, b'')]


@pytest.mark.parametrize('decoder_cls', [PcMessageDecoder, RoverMessageDecoder])
def test_decoder_clears_buffer_past_max_frame(decoder_cls):
    dec = decoder_cls()
    assert MAX_FRAME == 256

    # Feed MAX_FRAME bytes with no delimiter -> still buffered
    assert dec.feed(b'\x01' * MAX_FRAME) == []
    assert len(dec._buf) == MAX_FRAME

    # One more byte without delimiter -> buffer cleared
    assert dec.feed(b'\x01') == []
    assert len(dec._buf) == 0

    # Recovers cleanly on the next valid message
    good = pc_build_message(COMMAND, CMD_DRIVE, 9, bytes([0x00, 0x7F]))
    assert dec.feed(good) == [(COMMAND, CMD_DRIVE, 9, bytes([0x00, 0x7F]))]


def test_to_byte_and_from_byte():
    assert pc_to_byte(-1.0) == spi_to_byte(-1.0) == (-127 & 0xFF)
    assert pc_to_byte(0.0) == spi_to_byte(0.0) == 0
    assert pc_to_byte(1.0) == spi_to_byte(1.0) == 127

    # Clamping
    assert pc_to_byte(-2.5) == spi_to_byte(-2.5) == (-127 & 0xFF)
    assert pc_to_byte(2.5) == spi_to_byte(2.5) == 127

    # Verified vector values
    assert pc_to_byte(0.75) == 0x5F
    assert pc_to_byte(-0.5) == 0xC0

    # from_byte at -1, 0, 1 and 0x80 (-128) edge case
    assert from_byte(-127 & 0xFF) == -1.0
    assert from_byte(0) == 0.0
    assert from_byte(127) == 1.0
    assert from_byte(0x80) == -1.0
