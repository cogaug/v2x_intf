"""Typed sub-messages carried in ITTCustomMessage (msg_id 254).

Every typed custom message starts with a common header (big-endian):

    offset size field
    0      2    msg_id   = 254 (ITTCustomMessage, used by receive dispatch)
<<<<<<< Updated upstream
    2      2    msg_type (0x0000 reserved; 0x0001 RecognitionEx; ...)
=======
    2      2    msg_type (0x0000 reserved; 0x0001 RecognitionEx;
                          0x0002 Situation; 0x0003 Negotiation; ...)
>>>>>>> Stashed changes
    4      1    version  (per msg_type, starting at 1)
    5      2    body length N (must equal the rest of the datagram)
    7      N    body     (layout defined by msg_type/version)

A 254 datagram whose header does not parse, or whose msg_type has no codec,
is passed through as raw bytes, so existing 254 applications keep working.

To add a message type: write a codec class with MSG_TYPE, VERSION,
encode(data) -> body and decode(body, version) -> data, then register it in
the receiver (see v2x_intf_pkg.ros.bridge_node).
"""

import struct
from dataclasses import replace
from typing import Mapping, Optional, Tuple

from v2x_core.protocol.v2xmsg import ITT_CUSTOM_MSG_ID

HEADER = struct.Struct(">HHBH")
HEADER_LEN = HEADER.size  # 7
MAX_BODY_LEN = 0xFFFF

MSG_TYPE_RECOGNITION_EX = 0x0001
<<<<<<< Updated upstream
=======
MSG_TYPE_SITUATION = 0x0002
MSG_TYPE_NEGOTIATION = 0x0003
>>>>>>> Stashed changes

# Vehicle heading in 0.0125 degree units (same scale as SDSM object heading).
HEADING_UNIT = 0.0125
HEADING_MAX = 28799
HEADING_UNAVAILABLE = 28800


class IttCustomError(ValueError):
    """Raised for malformed typed ITTCustomMessage data."""


def pack_itt(msg_type: int, version: int, body: bytes) -> bytes:
    """Return a typed ITTCustomMessage datagram (header + body)."""
    if not 1 <= msg_type <= 0xFFFF:
        raise IttCustomError(f"msg_type must be 1..65535: {msg_type}")
    if not 1 <= version <= 0xFF:
        raise IttCustomError(f"version must be 1..255: {version}")
    if len(body) > MAX_BODY_LEN:
        raise IttCustomError(f"body too long: {len(body)} bytes")
    return HEADER.pack(ITT_CUSTOM_MSG_ID, msg_type, version, len(body)) + body


def parse_itt(data: bytes) -> Tuple[int, int, bytes]:
    """Return (msg_type, version, body) of a typed ITTCustomMessage."""
    if len(data) < HEADER_LEN:
        raise IttCustomError(f"too short for header: {len(data)} bytes")
    msg_id, msg_type, version, length = HEADER.unpack_from(data)
    if msg_id != ITT_CUSTOM_MSG_ID:
        raise IttCustomError(f"msg_id is not {ITT_CUSTOM_MSG_ID}: {msg_id}")
    if msg_type == 0:
        raise IttCustomError("msg_type 0 is reserved")
    if version == 0:
        raise IttCustomError("version 0 is invalid")
    if length != len(data) - HEADER_LEN:
        raise IttCustomError(
            f"body length {length} != {len(data) - HEADER_LEN} bytes received"
        )
    return msg_type, version, bytes(data[HEADER_LEN:])


def encode_typed(codec, data) -> bytes:
    """Encode data with a registered codec into a typed datagram."""
    return pack_itt(codec.MSG_TYPE, codec.VERSION, codec.encode(data))


def decode_typed(
    data: bytes, codecs: Mapping[int, object]
) -> Optional[Tuple[int, object]]:
    """Return (msg_type, decoded data), or None to pass the datagram raw.

    None means the header did not parse or msg_type has no codec. A decode
    error of a registered msg_type is raised (ValueError, RuntimeError).
    """
    try:
        msg_type, version, body = parse_itt(data)
    except IttCustomError:
        return None
    codec = codecs.get(msg_type)
    if codec is None:
        return None
    return msg_type, codec.decode(body, version)


def encode_heading(heading: Optional[float]) -> int:
    """Degrees (north 0, clockwise) to 0.0125 units; None/negative = n/a."""
    if heading is None or heading < 0:
        return HEADING_UNAVAILABLE
    return min(round((float(heading) % 360.0) / HEADING_UNIT), HEADING_MAX)


def decode_heading(value: int) -> Optional[float]:
    """0.0125 units to degrees; HEADING_UNAVAILABLE -> None."""
    if value == HEADING_UNAVAILABLE:
        return None
    if value > HEADING_MAX:
        raise IttCustomError(f"vehicle heading out of range: {value}")
    return value * HEADING_UNIT


class RecognitionExCodec:
    """0x0001 RecognitionEx: Recognition plus the sending vehicle heading.

    Body v1: vehicle_heading uint16 (0.0125 deg, 28800 = unavailable)
             followed by the SDSM UPER MessageFrame of RecognitionCodec.
    """

    MSG_TYPE = MSG_TYPE_RECOGNITION_EX
    VERSION = 1
    NAME = "RecognitionEx"

    def __init__(self, recognition_codec):
        # Share the bridge's RecognitionCodec: ASN.1 compiles only once.
        self._sdsm = recognition_codec

    def encode(self, data) -> bytes:
        """Return the v1 body for RecognitionData (heading may be None)."""
        frame = self._sdsm.encode(data)
        return struct.pack(">H", encode_heading(data.heading)) + frame

    def decode(self, body: bytes, version: int):
        """Return RecognitionData with heading from a RecognitionEx body."""
        if version != self.VERSION:
            raise IttCustomError(f"unsupported RecognitionEx version {version}")
        if len(body) < 3:
            raise IttCustomError(f"RecognitionEx body too short: {len(body)}")
        heading = decode_heading(struct.unpack_from(">H", body)[0])
        return replace(self._sdsm.decode(bytes(body[2:])), heading=heading)
