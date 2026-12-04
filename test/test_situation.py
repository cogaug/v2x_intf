"""Tests for the 0x0002 Situation ITT custom message (ITT-V2V.asn)."""

import pytest

from v2x_core.protocol.itt_custom import (
    MSG_TYPE_SITUATION,
    IttCustomError,
    decode_typed,
    encode_typed,
    parse_itt,
)
from v2x_core.protocol.saej2735 import SaeAsn1Error
from v2x_core.protocol.situation import (
    ACCEL_UNAVAILABLE,
    PATH_TIME_UNAVAILABLE,
    SPEED_UNAVAILABLE,
    OtherVehicleData,
    PathPointData,
    SituationCodec,
    SituationData,
    SituationSceneData,
    encode_accel,
    encode_path_time,
    encode_speed,
)


@pytest.fixture(scope="module")
def codec():
    return SituationCodec()


def _path(count=20):
    return [PathPointData(x=1.25 * i, y=-0.5 * i, v=10.0, dt=0.1 * i)
            for i in range(count)]


def _other(index=0, path=20):
    return OtherVehicleData(
        vehicle_id=100 + index,
        position=(37.5012345, 127.0398765),
        heading=270.0,
        velocity=12.5,
        acceleration=(-1.5, 0.25),
        state=3,
        path=_path(path),
    )


def _situation(others=1, scenes=1, path=20):
    return SituationData(
        vehicle_id=7,
        time=[2026, 12, 4, 10, 20, 30, 123000],
        position=(37.4998765, 127.0381234),
        heading=90.0,
        velocity=8.0,
        acceleration=(0.5, None),
        vehicle_class=1,
        state=2,
        path=_path(path),
        other_vehicles=[_other(i, path) for i in range(others)],
        scenes=[SituationSceneData(scenario_type=4, target_path=_path(path))
                for _ in range(scenes)],
    )


def _assert_close(decoded, expected):
    """Compare dataclasses, allowing the SAE quantization of floats."""
    if isinstance(expected, float):
        assert decoded == pytest.approx(expected, abs=1e-6)
    elif isinstance(expected, (list, tuple)):
        assert len(decoded) == len(expected)
        for a, b in zip(decoded, expected):
            _assert_close(a, b)
    elif hasattr(expected, "__dataclass_fields__"):
        for name in expected.__dataclass_fields__:
            _assert_close(getattr(decoded, name), getattr(expected, name))
    else:
        assert decoded == expected


def test_round_trip(codec):
    message = _situation(others=2, scenes=1)
    data = encode_typed(codec, message)
    assert data[:5] == b"\x00\xfe\x00\x02\x01"
    msg_type, decoded = decode_typed(data, {MSG_TYPE_SITUATION: codec})
    assert msg_type == MSG_TYPE_SITUATION
    _assert_close(decoded, message)


def test_empty_lists_and_unavailable(codec):
    message = SituationData(vehicle_id=0, time=[], position=(0.0, 0.0))
    other = OtherVehicleData(vehicle_id=2, position=(-33.0, -70.0))
    message.other_vehicles = [other]
    message.path = [PathPointData(x=-1.0, y=2.0)]
    decoded = codec.decode(codec.encode(message), 1)
    assert decoded == message
    assert decoded.heading is None and decoded.velocity is None
    assert decoded.acceleration == (None, None)
    assert decoded.path[0].v is None and decoded.path[0].dt is None


def test_quantization(codec):
    message = _situation(others=0, scenes=0, path=0)
    message.heading = 123.4567
    message.path = [PathPointData(x=1.234, y=-5.678, v=3.331, dt=0.123)]
    decoded = codec.decode(codec.encode(message), 1)
    assert decoded.heading == pytest.approx(123.4625)
    point = decoded.path[0]
    assert (point.x, point.y) == pytest.approx((1.23, -5.68))
    assert (point.v, point.dt) == pytest.approx((3.34, 0.12))


@pytest.mark.parametrize("function, value, expected", [
    (encode_speed, None, SPEED_UNAVAILABLE),
    (encode_speed, -0.1, SPEED_UNAVAILABLE),
    (encode_speed, float("nan"), SPEED_UNAVAILABLE),
    (encode_speed, 0.0, 0),
    (encode_speed, 500.0, 8190),
    (encode_accel, None, ACCEL_UNAVAILABLE),
    (encode_accel, -1.5, -150),
    (encode_accel, 30.0, 2000),
    (encode_accel, -30.0, -2000),
    (encode_path_time, None, PATH_TIME_UNAVAILABLE),
    (encode_path_time, -1.0, PATH_TIME_UNAVAILABLE),
    (encode_path_time, 0.0, 0),
    (encode_path_time, 1000.0, 65534),
])
def test_unit_conversion(function, value, expected):
    assert function(value) == expected


def test_worst_case_size(codec):
    """All paths 20 points: 77 bits a point, about 210 B per other vehicle."""
    base = len(codec.encode(_situation(others=0, scenes=0)))
    one = len(codec.encode(_situation(others=1, scenes=0)))
    assert 200 <= one - base <= 215
    assert len(encode_typed(codec, _situation(others=3, scenes=0))) <= 1000
    assert len(encode_typed(codec, _situation(others=5, scenes=0))) <= 1400
    assert len(encode_typed(codec, _situation(others=8, scenes=0))) <= 2000


@pytest.mark.parametrize("change, match", [
    (lambda m: setattr(m, "path", _path(21)), "max 20"),
    (lambda m: setattr(m, "position", (91.0, 0.0)), "latitude"),
    (lambda m: setattr(m, "position", (0.0, 181.0)), "longitude"),
    (lambda m: setattr(m, "vehicle_id", 128), "vehicle_id must be 0..127"),
    (lambda m: setattr(m, "vehicle_id", -1), "vehicle_id"),
    (lambda m: setattr(m, "vehicle_class", 8), "vehicle_class must be 0..7"),
    (lambda m: setattr(m, "state", 8), "vehicle_state must be 0..7"),
    (lambda m: setattr(m, "scenes", [SituationSceneData(65536)]),
     "scenario_type"),
    (lambda m: setattr(m, "other_vehicles", [_other(28)]),
     "other_vehicle_id"),
    (lambda m: setattr(m, "other_vehicles", [
        OtherVehicleData(1, (0.0, 0.0), state=8)]),
     "other_vehicle_state must be 0..7"),
    (lambda m: setattr(m, "other_vehicles", [
        OtherVehicleData(1, (0.0, 0.0)) for _ in range(128)]),
     "max 127"),
    (lambda m: setattr(m, "time", [2 ** 31]), "int32"),
    (lambda m: setattr(m, "path", [PathPointData(x=90000.0, y=0.0)]), "x"),
])
def test_encode_rejects(codec, change, match):
    message = _situation(others=0, scenes=0, path=1)
    change(message)
    with pytest.raises(ValueError, match=match):
        codec.encode(message)


def test_max_other_vehicles(codec):
    message = _situation(others=0, scenes=0, path=0)
    message.other_vehicles = [
        OtherVehicleData(i, (0.0, 0.0)) for i in range(127)]
    decoded = codec.decode(codec.encode(message), 1)
    assert len(decoded.other_vehicles) == 127
    assert decoded.other_vehicles[-1].vehicle_id == 126


def test_encode_rejects_wrong_type(codec):
    with pytest.raises(TypeError):
        codec.encode(object())


def test_decode_rejects(codec):
    body = codec.encode(_situation(others=0, scenes=0, path=0))
    with pytest.raises(IttCustomError, match="version"):
        codec.decode(body, 2)
    with pytest.raises(SaeAsn1Error):
        codec.decode(body[:5], 1)


def test_body_is_plain_uper(codec):
    message = _situation(others=0, scenes=0, path=0)
    _, version, body = parse_itt(encode_typed(codec, message))
    assert version == 1
    assert body == codec.encode(message)
