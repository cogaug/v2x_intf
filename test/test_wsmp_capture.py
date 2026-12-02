"""Tests for WSMP/1609.2 unwrapping and pcap extraction of field captures."""

import io
import json
import struct

import pytest

from test_v2xmsg import _sdsm
from v2x_core.protocol.saej2735 import SaeJ2735Codec, encode_sdsm_frame
from v2x_core.protocol.wsmp import (
    CAPTURE_HEADER_LEN,
    WsmpError,
    parse_capture_record,
    parse_ieee1609dot2,
    parse_wsmp,
)
from v2x_core.tools.pcap_extract import (
    PcapError,
    extract,
    format_summary,
    iter_udp_payloads,
)

FCS = b"\xde\xad\xbe\xef"
# Same layout as the field capture: channel, data rate, tx power elements.
EXTENSIONS = bytes([0x03, 0x0F, 0x01, 0x01, 0x10, 0x01, 0x0C, 0x04, 0x01, 0x80])


def _oer_len(n):
    if n < 0x80:
        return bytes([n])
    body = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(body)]) + body


def _count_len(n):
    return bytes([n]) if n < 0x80 else bytes([0x80 | (n >> 8), n & 0xFF])


def _unsecured(payload):
    return b"\x03\x80" + _oer_len(len(payload)) + payload


def _signed(payload):
    # hashId sha256, SignedDataPayload{data}, then dummy headerInfo/signature
    return b"\x03\x81\x00\x40" + _unsecured(payload) + b"\x55" * 80


def _wsmp(wsm, psid=b"\xc1\x1f\x10", extensions=None):
    n_header = b"\x0b" + extensions if extensions else b"\x03"
    return n_header + b"\x00" + psid + _count_len(len(wsm)) + wsm


def _record(wsmp):
    return b"\x00" * (CAPTURE_HEADER_LEN - 1) + b"\x01" + wsmp + FCS


def _pcap(records, dst_port=9001):
    out = io.BytesIO()
    out.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 262144, 1))
    for n, rec in enumerate(records):
        udp = struct.pack(">HHHH", 52575, dst_port, 8 + len(rec), 0) + rec
        ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 0, 0, 64,
                         17, 0, b"\x7f\x00\x00\x01", b"\x7f\x00\x00\x01")
        frame = b"\x00" * 12 + b"\x08\x00" + ip + udp
        out.write(struct.pack("<IIII", 1_764_592_677 + n, 0, len(frame),
                              len(frame)))
        out.write(frame)
    return out.getvalue()


@pytest.fixture(scope="module")
def sdsm_frame():
    return encode_sdsm_frame(_sdsm())


def test_unsecured_short_frame():
    payload = b"\x00\x29" + b"\x11" * 20
    frame = parse_wsmp(_wsmp(_unsecured(payload)) + FCS)
    assert frame.psid == "c11f10"
    assert not frame.signed
    assert frame.payload == payload
    assert frame.message_id == 41
    assert frame.trailer_len == 4
    assert frame.extensions == {}


def test_signed_long_frame_with_extensions():
    payload = b"\x00\x12" + bytes(range(256)) * 3  # > 127: long lengths
    frame = parse_capture_record(
        _record(_wsmp(_signed(payload), b"\xc1\x00\x08", EXTENSIONS))
    )
    assert frame.psid == "c10008"
    assert frame.signed
    assert frame.payload == payload
    assert frame.message_id == 18
    assert frame.extensions == {0x0F: b"\x01", 0x10: b"\x0c", 0x04: b"\x80"}


def test_one_byte_psid():
    frame = parse_wsmp(_wsmp(_unsecured(b"\x00\x14\x00"), psid=b"\x20"))
    assert frame.psid == "20"


@pytest.mark.parametrize("data, reason", [
    (b"\x02\x80\x01\x00", "version"),
    (b"\x03\x82\x01\x00", "content"),
    (b"\x03\x81\x00\x60\x03\x80\x01\x00", "preamble"),
    (b"\x03\x80\x05\x00", "truncated"),
])
def test_ieee1609dot2_rejects(data, reason):
    with pytest.raises(WsmpError, match=reason):
        parse_ieee1609dot2(data)


def test_wsmp_rejects_bad_version_and_truncation():
    with pytest.raises(WsmpError, match="version"):
        parse_wsmp(b"\x02\x00\x20\x02\x03\x80")
    good = _wsmp(_unsecured(b"\x00\x29\x00\x00"))
    with pytest.raises(WsmpError, match="truncated"):
        parse_wsmp(good[:-2])


def test_pcap_reader_filters_port(tmp_path):
    path = tmp_path / "cap.pcap"
    path.write_bytes(_pcap([b"abc"], dst_port=9001) + _pcap([b"x"])[24:])
    assert [p for _, p in iter_udp_payloads(str(path))] == [b"abc", b"x"]
    assert list(iter_udp_payloads(str(path), port=1234)) == []


def test_pcap_reader_rejects_pcapng(tmp_path):
    path = tmp_path / "cap.pcapng"
    path.write_bytes(b"\x0a\x0d\x0d\x0a" + b"\x00" * 40)
    with pytest.raises(PcapError):
        list(iter_udp_payloads(str(path)))


def test_extract_decodes_sdsm(tmp_path, sdsm_frame):
    path = tmp_path / "cap.pcap"
    # messageId 300 is not in the J2735 table: decoded as raw open-type bytes
    unknown = b"\x01\x2c\x03\xaa\xbb\xcc"
    path.write_bytes(_pcap([
        _record(_wsmp(_signed(sdsm_frame), extensions=EXTENSIONS)),
        _record(_wsmp(_unsecured(sdsm_frame))),
        _record(_wsmp(_unsecured(unknown), b"\xc1\x1f\x11")),
        b"\x00" * 10,  # too short to be a capture record
    ]))
    out = io.StringIO()
    messages, errors = extract(str(path), SaeJ2735Codec(), jsonl=out)

    assert messages[("c11f10", True, 41, "SensorDataSharingMessage")] == 1
    assert messages[("c11f10", False, 41, "SensorDataSharingMessage")] == 1
    assert sum(errors.values()) == 1
    lines = [json.loads(line) for line in out.getvalue().splitlines()]
    assert lines[0]["value"]["refPos"] == {"lat": 375000000, "long": 1270000000}
    assert lines[0]["value"]["sourceID"] == "01020304"
    assert messages[("c11f11", False, 300, None)] == 1
    assert lines[2]["type"] is None
    assert lines[2]["value"] == "aabbcc"
    assert "SensorDataSharingMessage" in format_summary(messages, errors)


def test_extract_without_codec(tmp_path, sdsm_frame):
    path = tmp_path / "cap.pcap"
    path.write_bytes(_pcap([_record(_wsmp(_unsecured(sdsm_frame)))] * 3))
    messages, errors = extract(str(path), codec=None, limit=2)
    assert messages == {("c11f10", False, 41, None): 2}
    assert not errors
