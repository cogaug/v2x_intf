"""IEEE 1609.3 WSMP / IEEE 1609.2 unwrapping for raw over-the-air captures.

Field captures (e.g. logs/*.pcap, UDP to port 9001) carry one radio frame
per datagram:

    [capture record header, CAPTURE_HEADER_LEN bytes]
    [WSMP N-header (+ optional extension elements) | TPID | PSID | length]
    [IEEE 1609.2 Ieee1609Dot2Data: unsecured, or signed with unsecured inner]
    [J2735 UPER MessageFrame]
    [4-byte trailer (FCS)]

Only the layout observed in the field capture is supported; signatures are
not verified.
"""

from dataclasses import dataclass

# Capture record header (see v2x_core/README.md), not interpreted here:
#   0..7   default 0x00 (place of a UDP header)
#   8..9   RSSI 0, int16 little-endian (dBm)
#   10..11 RSSI 1, int16 little-endian (dBm)
#   12..15 PPPP (ProSe Per-Packet Priority), little-endian
#   16..19 source Layer-2 ID, big-endian
#   20..23 destination Layer-2 ID, big-endian (0x00FFFFFF = broadcast)
#   24..28 Family ID, big-endian (1 in the field capture)
CAPTURE_HEADER_LEN = 29

WSMP_VERSION = 3
IEEE1609DOT2_VERSION = 3
_UNSECURED_DATA = 0x80
_SIGNED_DATA = 0x81
# SignedDataPayload preamble: extension bit 0, data present, extDataHash absent
_SIGNED_PAYLOAD_DATA_ONLY = 0x40


class WsmpError(ValueError):
    """Raised when a frame does not match the supported WSMP/1609.2 layout."""


@dataclass(frozen=True)
class WsmpFrame:
    """One unwrapped WSM."""

    psid: str              # p-encoded PSID as hex, e.g. "c11f10"
    signed: bool           # True when the 1609.2 content was signedData
    payload: bytes         # application data (J2735 UPER MessageFrame)
    extensions: dict       # WSMP N-header extension elements {eid: bytes}
    trailer_len: int       # bytes after the WSM (4 = FCS in field captures)

    @property
    def message_id(self) -> int:
        """Leading 16 bits of a UPER MessageFrame (extension bit + messageId)."""
        if len(self.payload) < 2:
            raise WsmpError("payload shorter than a MessageFrame header")
        return (self.payload[0] << 8) | self.payload[1]


def _need(data: bytes, end: int, what: str) -> None:
    if end > len(data):
        raise WsmpError(f"truncated {what}: need {end} bytes, have {len(data)}")


def _count_length(data: bytes, i: int):
    """IEEE 1609.3 count-encoded length (1 or 2 bytes)."""
    _need(data, i + 1, "WSM length")
    if data[i] < 0x80:
        return data[i], i + 1
    if data[i] & 0xC0 != 0x80:
        raise WsmpError(f"unsupported WSM length prefix {data[i]:#04x}")
    _need(data, i + 2, "WSM length")
    return ((data[i] & 0x3F) << 8) | data[i + 1], i + 2


def _oer_length(data: bytes, i: int):
    """OER/COER length determinant (short or long form)."""
    _need(data, i + 1, "OER length")
    if data[i] < 0x80:
        return data[i], i + 1
    n = data[i] & 0x7F
    _need(data, i + 1 + n, "OER length")
    return int.from_bytes(data[i + 1:i + 1 + n], "big"), i + 1 + n


def _psid_size(first: int) -> int:
    if first < 0x80:
        return 1
    if first < 0xC0:
        return 2
    if first < 0xE0:
        return 3
    return 4


def parse_ieee1609dot2(data: bytes):
    """Return (signed, application data) from an Ieee1609Dot2Data."""
    _need(data, 2, "IEEE 1609.2 header")
    if data[0] != IEEE1609DOT2_VERSION:
        raise WsmpError(f"unsupported IEEE 1609.2 version {data[0]}")
    if data[1] == _UNSECURED_DATA:
        length, i = _oer_length(data, 2)
        _need(data, i + length, "unsecuredData")
        return False, bytes(data[i:i + length])
    if data[1] == _SIGNED_DATA:
        # hashId (1 byte), then ToBeSignedData.payload (SignedDataPayload)
        _need(data, 4, "signedData header")
        if data[3] != _SIGNED_PAYLOAD_DATA_ONLY:
            raise WsmpError(f"unsupported SignedDataPayload preamble {data[3]:#04x}")
        signed, payload = parse_ieee1609dot2(data[4:])
        if signed:
            raise WsmpError("nested signedData is not supported")
        return True, payload
    raise WsmpError(f"unsupported IEEE 1609.2 content {data[1]:#04x}")


def parse_wsmp(data: bytes, offset: int = 0) -> WsmpFrame:
    """Parse a WSMP frame starting at offset and unwrap its 1609.2 content."""
    i = offset
    _need(data, i + 1, "WSMP N-header")
    n_header = data[i]
    i += 1
    if n_header & 0x07 != WSMP_VERSION:
        raise WsmpError(f"unsupported WSMP version {n_header & 0x07}")
    extensions = {}
    if n_header & 0x08:
        _need(data, i + 1, "WSMP extension count")
        count = data[i]
        i += 1
        for _ in range(count):
            _need(data, i + 2, "WSMP extension element")
            eid, length = data[i], data[i + 1]
            _need(data, i + 2 + length, "WSMP extension element")
            extensions[eid] = bytes(data[i + 2:i + 2 + length])
            i += 2 + length
    _need(data, i + 2, "WSMP T-header")
    i += 1  # TPID
    psid_size = _psid_size(data[i])
    _need(data, i + psid_size, "PSID")
    psid = data[i:i + psid_size].hex()
    i += psid_size
    length, i = _count_length(data, i)
    _need(data, i + length, "WSM data")
    signed, payload = parse_ieee1609dot2(data[i:i + length])
    return WsmpFrame(
        psid=psid,
        signed=signed,
        payload=payload,
        extensions=extensions,
        trailer_len=len(data) - (i + length),
    )


def parse_capture_record(record: bytes) -> WsmpFrame:
    """Parse one field-capture datagram (record header + WSMP frame)."""
    return parse_wsmp(record, CAPTURE_HEADER_LEN)
