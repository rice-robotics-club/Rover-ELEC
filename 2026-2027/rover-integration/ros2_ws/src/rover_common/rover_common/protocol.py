"""Shared radio and SPI wire-protocol helpers (pure Python, no ROS runtime needed)."""

# ---- radio protocol constants (codes from the protocols PDF) ---------------
COMMAND, DATA = 0, 1        # the top bit of the type byte
CMD_DRIVE = 1               # command 1: drive motors, payload = right byte, left byte
CMD_ESTOP = 3               # command 3: turn off drive motors (e-stop), no payload
DATA_ACK = 2                # data 2: acknowledgement, payload = one status byte
MAX_FRAME = 256             # bytes; more than this with no 0x00 in sight is garbage

# ---- SPI protocol constants (fixed 10-byte frame) --------------------------
HEADER = bytes([0xAA, 0x55])
CODE_DRIVE = 0x01           # message code 1: set drive, payload = right byte, left byte
PAYLOAD_LEN = 4             # every frame has this many payload bytes, padded with zeros


def crc16_spi_fujitsu(data: bytes) -> int:
    """CRC-16/SPI-FUJITSU: poly 0x1021, init 0x1D0F, no reflection, no final XOR."""
    crc = 0x1D0F
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """Rewrite data so it contains no 0x00 (standard COBS)."""
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:      # longest block a code byte can describe
                out.append(0xFF)
                out += block
                block = bytearray()
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def cobs_decode(data: bytes):
    """Undo cobs_encode. Returns None if the data is not valid COBS."""
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        end = i + code
        if code == 0 or end > len(data):
            return None
        out += data[i + 1:end]
        i = end
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def to_byte(v: float) -> int:
    """-1.0 .. 1.0 -> signed 8-bit (value x 127, -127..127) as an unsigned byte."""
    return round(max(-1.0, min(1.0, v)) * 127) & 0xFF


def from_byte(b: int) -> float:
    """One signed byte (value x 127, twos complement) -> -1.0 .. 1.0. 0x80 (-128) counts as -1.0."""
    return max(-1.0, (b - 256 if b > 127 else b) / 127)


def build_message(kind: int, code: int, seq: int, payload: bytes = b'') -> bytes:
    """One complete radio message: COBS( type, seq, payload, CRC ) + 0x00."""
    body = bytes([(kind << 7) | code, seq]) + payload
    body += crc16_spi_fujitsu(body).to_bytes(2, 'big')
    return cobs_encode(body) + b'\x00'


class MessageDecoder:
    """Collects raw radio bytes and returns complete, CRC-checked messages.

    feed() returns a list of (kind, code, seq, payload). Messages that are not
    valid COBS, are too short, or fail the CRC are dropped.
    """

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes):
        self._buf.extend(data)
        messages = []
        while True:
            end = self._buf.find(b'\x00')
            if end < 0:
                break
            frame = bytes(self._buf[:end])
            del self._buf[:end + 1]
            if not frame:
                continue
            body = cobs_decode(frame)
            if body is None or len(body) < 4:          # type, seq, 2 CRC bytes
                continue
            if crc16_spi_fujitsu(body[:-2]) != int.from_bytes(body[-2:], 'big'):
                continue
            messages.append((body[0] >> 7, body[0] & 0x7F, body[1], body[2:-2]))
        if len(self._buf) > MAX_FRAME:  # no 0x00 in sight: junk, start over
            self._buf.clear()
        return messages


def build_frame(code: int, seq: int, payload: bytes) -> bytes:
    """0xAA 0x55 | code | seq | payload (padded to PAYLOAD_LEN) | CRC high | CRC low."""
    if len(payload) > PAYLOAD_LEN:
        raise ValueError(f'payload is {len(payload)} bytes, the frame holds {PAYLOAD_LEN}')
    body = bytes([code, seq]) + payload.ljust(PAYLOAD_LEN, b'\x00')
    return HEADER + body + crc16_spi_fujitsu(body).to_bytes(2, 'big')
