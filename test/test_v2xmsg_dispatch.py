"""Tests for V2XMessage receive dispatch and IFM packing (no ASN.1 needed)."""

import struct

import pytest

from v2x_core.protocol.v2xmsg import ITT_CUSTOM_MSG_ID, V2XMessage

# Example ITTCustomMessage body from v2x_intf_lib (msg_id, device_id, c1, c2, c3)
CUSTOM = struct.pack(">HIBBH", ITT_CUSTOM_MSG_ID, 0xF0E1D2C3, 1, 2, 3)


def _receive(data, **kwargs):
    calls = []
    V2XMessage(**kwargs).on_message(
        data, lambda *args: calls.append(args)
    )
    return calls


def _short_frame(msg_id, body):
    return struct.pack(">HB", msg_id, len(body)) + body


def _long_frame(msg_id, body):
    return struct.pack(">HH", msg_id, 0x8000 | len(body)) + body


def test_custom_message_is_dispatched_with_whole_datagram():
    assert _receive(CUSTOM) == [(254, "ITTCustomMessage", CUSTOM)]


def test_custom_message_bypasses_validity_check():
    assert _receive(CUSTOM, check_validity=False) == [
        (254, "ITTCustomMessage", CUSTOM)
    ]


def test_sae_short_frame():
    frame = _short_frame(41, b"abcde")
    assert _receive(frame) == [(41, "SensorDataSharingMessage", frame)]


def test_sae_frame_after_prefix_returns_slice_from_msg_id():
    frame = _short_frame(20, b"xyz")
    assert _receive(b"\xff\xff" + frame) == [(20, "BSM", frame)]


def test_sae_long_frame_boundary():
    frame = _long_frame(41, bytes(200))
    assert len(frame) > 127
    assert _receive(frame) == [(41, "SensorDataSharingMessage", frame)]


@pytest.mark.parametrize("body_len", [125, 126, 127])
def test_short_length_form_in_frame_over_127_bytes(body_len):
    # Field SDSMs of 129-130 bytes: content < 128 keeps the 1-byte length.
    frame = _short_frame(41, bytes(body_len))
    assert _receive(frame) == [(41, "SensorDataSharingMessage", frame)]


def test_long_length_form_for_content_of_128_bytes():
    frame = _long_frame(41, bytes(128))
    assert _receive(frame) == [(41, "SensorDataSharingMessage", frame)]


def test_fragmented_length_prefix_is_rejected():
    data = struct.pack(">HB", 41, 0xC1) + bytes(10)
    assert _receive(data) == [(None, None, data)]


def test_bad_length_is_reported_as_unknown():
    data = struct.pack(">HB", 41, 9) + b"abc"
    assert _receive(data) == [(None, None, data)]


def test_unknown_id_is_reported_as_unknown():
    data = b"\x12\x34\x05abcde"
    assert _receive(data) == [(None, None, data)]


def test_too_short_datagram_is_dropped():
    assert _receive(b"\x00\xfe") == []


def test_on_message_requires_callback():
    with pytest.raises(ValueError):
        V2XMessage().on_message(CUSTOM, None)


def test_pack_custom_message():
    packed = V2XMessage().pack_ifm_message(CUSTOM, "ITTCustomMessage")
    assert b"Type=ITTCustomMessage\n" in packed
    assert b"PSID=016792\n" in packed
    assert b"Priority=6\n" in packed
    assert b"TxChannel=183\n" in packed
    assert packed.endswith(f"Payload={CUSTOM.hex()}\n".encode())


def test_pack_infers_type_from_leading_msg_id():
    assert b"Type=ITTCustomMessage\n" in V2XMessage().pack_ifm_message(CUSTOM)
    sdsm = V2XMessage().pack_ifm_message(_short_frame(41, b"abc"))
    assert b"Type=SensorDataSharingMessage\n" in sdsm
    assert b"PSID=8010\n" in sdsm


def test_pack_unknown_uses_defaults():
    packed = V2XMessage().pack_ifm_message(b"\x12\x34\x00", "Foo")
    assert b"Type=Foo\n" in packed
    assert f"PSID={0x1234}\n".encode() in packed
    assert b"TxChannel=CCH\n" in packed


def test_tx_mode_is_configurable():
    assert b"TxMode=ALT\n" in V2XMessage().pack_ifm_message(CUSTOM)
    assert b"TxMode=CONT\n" in V2XMessage(tx_mode="CONT").pack_ifm_message(CUSTOM)


def test_pack_rejects_short_payload():
    with pytest.raises(ValueError):
        V2XMessage().pack_ifm_message(b"\x00")
