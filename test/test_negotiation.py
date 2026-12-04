"""Tests for the 0x0003 Negotiation ITT custom message (ITT-V2V.asn)."""

import pytest

from v2x_core.protocol.itt_custom import (
    MSG_TYPE_NEGOTIATION,
    IttCustomError,
    decode_typed,
    encode_typed,
)
from v2x_core.protocol.negotiation import (
    NegotiationCodec,
    NegotiationData,
    RequiredData,
)
from v2x_core.protocol.saej2735 import SaeAsn1Error
from v2x_core.protocol.situation import PathPointData


@pytest.fixture(scope="module")
def codec():
    return NegotiationCodec()


def _path(count=20):
    return [PathPointData(x=1.25 * i, y=-0.5 * i, v=10.0, dt=0.1 * i)
            for i in range(count)]


def _required(index=0, path=20):
    return RequiredData(
        current_situation=65535 - index,
        vehicle_id=index % 128,
        required_state=7,
        target_path=_path(path),
        path_time=3.5,
    )


def _negotiation(actions=1, path=20):
    return NegotiationData(
        vehicle_id=7,
        time=[2026, 12, 4, 10, 20, 30, 123000],
        required_actions=[_required(i, path) for i in range(actions)],
    )


def test_round_trip(codec):
    message = _negotiation(actions=2)
    data = encode_typed(codec, message)
    assert data[:5] == b"\x00\xfe\x00\x03\x01"
    msg_type, decoded = decode_typed(data, {MSG_TYPE_NEGOTIATION: codec})
    assert msg_type == MSG_TYPE_NEGOTIATION
    assert decoded.vehicle_id == 7 and decoded.time == message.time
    assert len(decoded.required_actions) == 2
    for got, sent in zip(decoded.required_actions, message.required_actions):
        assert (got.current_situation, got.vehicle_id, got.required_state) \
            == (sent.current_situation, sent.vehicle_id, sent.required_state)
        assert got.path_time == pytest.approx(3.5)
        assert len(got.target_path) == 20
        assert got.target_path[-1].x == pytest.approx(23.75)
        assert got.target_path[-1].dt == pytest.approx(1.9)


def test_empty_and_unavailable(codec):
    message = NegotiationData(vehicle_id=0, time=[])
    assert codec.decode(codec.encode(message), 1) == message
    message.required_actions = [RequiredData(0, 0, path_time=-1.0)]
    decoded = codec.decode(codec.encode(message), 1)
    assert decoded.required_actions[0].path_time is None
    assert decoded.required_actions[0].target_path == []


def test_max_required_actions(codec):
    message = _negotiation(actions=127, path=0)
    decoded = codec.decode(codec.encode(message), 1)
    assert len(decoded.required_actions) == 127


def test_size(codec):
    """20-point target path: about 200 B per required action."""
    base = len(codec.encode(_negotiation(actions=0)))
    one = len(codec.encode(_negotiation(actions=1)))
    assert 195 <= one - base <= 205
    assert len(encode_typed(codec, _negotiation(actions=9))) <= 2000


@pytest.mark.parametrize("change, match", [
    (lambda m: setattr(m, "vehicle_id", 128), "vehicle_id must be 0..127"),
    (lambda m: setattr(m, "time", [2 ** 31]), "int32"),
    (lambda m: setattr(m, "required_actions", [_required(0)] * 128),
     "max 127"),
    (lambda m: setattr(m.required_actions[0], "current_situation", 65536),
     "current_situation must be 0..65535"),
    (lambda m: setattr(m.required_actions[0], "vehicle_id", 128),
     "required_vehicle_id must be 0..127"),
    (lambda m: setattr(m.required_actions[0], "required_state", 8),
     "required_state must be 0..7"),
    (lambda m: setattr(m.required_actions[0], "target_path", _path(21)),
     "max 20"),
])
def test_encode_rejects(codec, change, match):
    message = _negotiation(actions=1, path=1)
    change(message)
    with pytest.raises(ValueError, match=match):
        codec.encode(message)


def test_encode_rejects_wrong_type(codec):
    with pytest.raises(TypeError):
        codec.encode(object())


def test_decode_rejects(codec):
    body = codec.encode(_negotiation(actions=1, path=0))
    with pytest.raises(IttCustomError, match="version"):
        codec.decode(body, 2)
    with pytest.raises(SaeAsn1Error):
        codec.decode(body[:3], 1)
