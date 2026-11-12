"""Telemetry frame format v1 (ESP32 -> laptop). Spec: docs/telemetry_protocol.md.

One frame, little-endian:
  magic   2 bytes  b"KR"
  version u8       1
  flags   u8       bit0 = SIMULATED (mock ESP32, not the car)
  seq     u16      +1 per frame, wraps; gaps = lost frames
  boot_id u16      random per ESP32 power-up; a change means the board restarted
  t_ms    u32      ESP32 monotonic milliseconds
  count   u8       number of entries
  count x entry:   id u8, status u8, value float32
  crc     u16      CRC-16/CCITT-FALSE over every byte above

Transports: UDP sends one frame per datagram. A byte stream (USB serial) sends
each frame COBS-encoded and terminated by a single 0x00 byte.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

MAGIC = b"KR"
VERSION = 1
FLAG_SIMULATED = 0x01
HEADER = struct.Struct("<2sBBHHIB")
ENTRY = struct.Struct("<BBf")
CRC = struct.Struct("<H")
MAX_ENTRIES = 255
MAX_FRAME = HEADER.size + ENTRY.size * MAX_ENTRIES + CRC.size


class FrameError(ValueError):
    pass


@dataclass
class Frame:
    seq: int
    boot_id: int
    t_ms: int
    entries: list[tuple[int, int, float]] = field(default_factory=list)  # (id, status, value)
    flags: int = 0

    @property
    def simulated(self) -> bool:
        return bool(self.flags & FLAG_SIMULATED)


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout)."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(frame: Frame) -> bytes:
    if len(frame.entries) > MAX_ENTRIES:
        raise FrameError(f"{len(frame.entries)} entries, max {MAX_ENTRIES}")
    body = bytearray(HEADER.pack(MAGIC, VERSION, frame.flags, frame.seq & 0xFFFF, frame.boot_id & 0xFFFF,
                                 frame.t_ms & 0xFFFFFFFF, len(frame.entries)))
    for cid, status, value in frame.entries:
        body += ENTRY.pack(cid, status, value)
    body += CRC.pack(crc16(body))
    return bytes(body)


def decode(data: bytes) -> Frame:
    if len(data) < HEADER.size + CRC.size:
        raise FrameError("frame too short")
    magic, version, flags, seq, boot_id, t_ms, count = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise FrameError("bad magic")
    if version != VERSION:
        raise FrameError(f"unsupported version {version}")
    end = HEADER.size + count * ENTRY.size
    if len(data) != end + CRC.size:
        raise FrameError("length does not match entry count")
    if CRC.unpack_from(data, end)[0] != crc16(data[:end]):
        raise FrameError("CRC mismatch")
    entries = [ENTRY.unpack_from(data, HEADER.size + i * ENTRY.size) for i in range(count)]
    return Frame(seq, boot_id, t_ms, entries, flags)


# ------------------------------------------------------------------ COBS
def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    block = bytearray()
    for b in data:
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block.clear()
        else:
            block.append(b)
            if len(block) == 254:
                out.append(255)
                out += block
                block.clear()
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0 or i + code > n:
            raise FrameError("bad COBS block")
        out += data[i + 1:i + code]
        i += code
        if code < 255 and i < n:
            out.append(0)
    return bytes(out)


def stream_encode(frame: Frame) -> bytes:
    """Frame bytes as sent on a serial byte stream: COBS + 0x00 delimiter."""
    return cobs_encode(encode(frame)) + b"\x00"


class StreamDecoder:
    """Reassembles frames from a byte stream (USB serial). Counts bad frames instead of raising."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.errors = 0

    def feed(self, data: bytes) -> list[Frame]:
        frames = []
        self._buf += data
        while True:
            end = self._buf.find(0)
            if end < 0:
                if len(self._buf) > 2 * MAX_FRAME:  # garbage with no delimiter: resync
                    self._buf.clear()
                    self.errors += 1
                break
            chunk = bytes(self._buf[:end])
            del self._buf[:end + 1]
            if not chunk:
                continue
            try:
                frames.append(decode(cobs_decode(chunk)))
            except FrameError:
                self.errors += 1
        return frames
