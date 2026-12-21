"""Tests for typed ITTCustomMessage header and the RecognitionEx codec."""

import datetime
import struct

import pytest

from v2x_core.protocol import (
    DetectedObjectData,
    RecognitionCodec,
    RecognitionData,
)
from v2x_core.protocol.itt_custom import (
    HEADER_LEN,
    HEADING_UNAVAILABLE,
    MSG_TYPE_RECOGNITION_EX,
    IttCustomError,
    RecognitionExCodec,
    decode_heading,
    decode_typed,
    encode_heading,
    encode_typed,
    pack_itt,
    parse_itt,
)
from v2x_core.protocol.v2xmsg import V2XMessage

# v2x_intf_lib example layout (msg_id, device_id, c1, c2, c3): must stay raw.
LEGACY = struct.pack(">HIBBH", 254, 0xF0E1D2C3, 1, 2, 3)


def _recognition(heading=None):
    timestamp = datetime.datetime(2026, 8, 4, 12, 30, 10, 123000)
    return RecognitionData(
        source_id=42,
        timestamp=timestamp,
        position=(37.5, 127.0),
        objects=[DetectedObjectData(
            detection_time=timestamp + datetime.timedelta(milliseconds=100),
            position=(1.2, -3.4),
            velocity=10.0,
            heading=90.0,
            object_class=1,
            confidence=90,
        )],
        heading=heading,
    )


class _EchoCodec:
    MSG_TYPE = 0x0002
    VERSION = 1
    NAME = "Echo"

    def encode(self, data):
        return data

    def decode(self, body, version):
        return body


@pytest.fixture(scope="module")
def ex_codec():
    return RecognitionExCodec(RecognitionCodec())


def test_header_layout():
    data = pack_itt(0x0102, 3, b"abc")
    assert data == b"\x00\xfe\x01\x02\x03\x00\x03abc"
    assert len(data) == HEADER_LEN + 3
    assert parse_itt(data) == (0x0102, 3, b"abc")


def test_empty_body():
    assert parse_itt(pack_itt(1, 1, b"")) == (1, 1, b"")


@pytest.mark.parametrize("data, reason", [
    (b"\x00\xfe\x00\x01\x01\x00", "too short"),
    (b"\x00\xfd\x00\x01\x01\x00\x00", "msg_id"),
    (b"\x00\xfe\x00\x00\x01\x00\x00", "reserved"),
    (b"\x00\xfe\x00\x01\x00\x00\x00", "version"),
    (b"\x00\xfe\x00\x01\x01\x00\x02a", "length"),
    (b"\x00\xfe\x00\x01\x01\x00\x00a", "length"),
])
def test_parse_rejects(data, reason):
    with pytest.raises(IttCustomError, match=reason):
        parse_itt(data)


@pytest.mark.parametrize("args", [(0, 1, b""), (1, 0, b""), (1, 256, b""),
                                  (0x10000, 1, b""), (1, 1, bytes(0x10000))])
def test_pack_rejects(args):
    with pytest.raises(IttCustomError):
        pack_itt(*args)


def test_legacy_custom_message_is_not_typed():
    with pytest.raises(IttCustomError):
        parse_itt(LEGACY)
    assert decode_typed(LEGACY, {0xF0E1: _EchoCodec()}) is None


def test_decode_typed_dispatch():
    codecs = {_EchoCodec.MSG_TYPE: _EchoCodec()}
    data = encode_typed(_EchoCodec(), b"xyz")
    assert decode_typed(data, codecs) == (2, b"xyz")
    assert decode_typed(pack_itt(3, 1, b"xyz"), codecs) is None  # unknown


def test_typed_message_uses_custom_dispatch():
    data = encode_typed(_EchoCodec(), b"xyz")
    calls = []
    V2XMessage().on_message(data, lambda *args: calls.append(args))
    assert calls == [(254, "ITTCustomMessage", data)]
    packed = V2XMessage().pack_ifm_message(data, "ITTCustomMessage")
    assert b"PSID=016792\n" in packed


@pytest.mark.parametrize("degrees, value", [
    (None, HEADING_UNAVAILABLE),
    (-1.0, HEADING_UNAVAILABLE),
    (float("nan"), HEADING_UNAVAILABLE),
    (float("inf"), HEADING_UNAVAILABLE),
    (float("-inf"), HEADING_UNAVAILABLE),
    (0.0, 0),
    (90.0, 7200),
    (359.99, 28799),
    (359.9999, 28799),  # rounds to 28800: clamped, not "unavailable"
    (360.0, 0),
    (450.0, 7200),
])
def test_encode_heading(degrees, value):
    assert encode_heading(degrees) == value


def test_decode_heading():
    assert decode_heading(7200) == 90.0
    assert decode_heading(HEADING_UNAVAILABLE) is None
    with pytest.raises(IttCustomError):
        decode_heading(28801)


@pytest.mark.parametrize("heading", [123.4625, 0.0, None])
def test_recognition_ex_round_trip(ex_codec, heading):
    data = encode_typed(ex_codec, _recognition(heading))
    assert data[:5] == b"\x00\xfe\x00\x01\x01"
    msg_type, decoded = decode_typed(data, {MSG_TYPE_RECOGNITION_EX: ex_codec})
    assert msg_type == MSG_TYPE_RECOGNITION_EX
    assert decoded == _recognition(heading)


def test_recognition_ex_body_is_heading_then_sdsm(ex_codec):
    message = _recognition(90.0)
    _, _, body = parse_itt(encode_typed(ex_codec, message))
    assert body[:2] == b"\x1c\x20"
    assert body[2:4] == b"\x00\x29"  # SDSM MessageFrame (DSRCmsgID 41)


def test_recognition_ex_rejects_bad_version_and_body(ex_codec):
    with pytest.raises(IttCustomError, match="version"):
        ex_codec.decode(b"\x1c\x20\x00\x29\x00", 2)
    with pytest.raises(IttCustomError, match="short"):
        ex_codec.decode(b"\x1c\x20", 1)
    codecs = {MSG_TYPE_RECOGNITION_EX: ex_codec}
    with pytest.raises(RuntimeError):  # SaeAsn1Error: bad SDSM frame
        decode_typed(pack_itt(1, 1, b"\x70\x00\x00\x29\x00"), codecs)


def test_plain_sdsm_has_no_heading(ex_codec):
    codec = RecognitionCodec()
    assert codec.decode(codec.encode(_recognition(90.0))).heading is None
