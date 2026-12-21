"""SDSM time, unavailable and non-finite values, without the ASN.1 module.

RecognitionCodec.decode() accepts a decoded dictionary, and encode() gets a
fake SAE codec that returns the SDSM dictionary it was given.
"""

import datetime
import math

import pytest

from v2x_core.protocol import (
    DetectedObjectData,
    RecognitionCodec,
    RecognitionData,
    saej2735,
)

STAMP = {
    "year": 2026, "month": 12, "day": 31,
    "hour": 23, "minute": 59, "second": 30123,
}
TIME = datetime.datetime(2026, 12, 31, 23, 59, 30, 123000)


@pytest.fixture
def codec(monkeypatch):
    sae = saej2735.SaeJ2735Codec
    monkeypatch.setattr(sae, "__init__", lambda self, _directory=None: None)
    monkeypatch.setattr(sae, "encode_sdsm", lambda self, sdsm: sdsm)
    return RecognitionCodec()


def _sdsm(stamp=STAMP, speed=500, heading=7200):
    return {
        "sourceID": b"\x00\x00\x00\x07",
        "sDSMTimeStamp": stamp,
        "refPos": {"lat": 375000000, "long": 1270000000},
        "objects": [{"detObjCommon": {
            "objType": "vehicle",
            "objTypeCfd": 90,
            "measurementTime": -100,
            "pos": {"offsetX": 10, "offsetY": 20},
            "speed": speed,
            "heading": heading,
        }}],
    }


def _message(timestamp=TIME, vehicle_position=(37.5, 127.0), **fields):
    values = {
        "detection_time": TIME, "position": (1.0, 2.0), "velocity": 10.0,
        "heading": 90.0, "object_class": 1, "confidence": 90, **fields,
    }
    return RecognitionData(
        source_id=7, timestamp=timestamp, position=vehicle_position,
        objects=[DetectedObjectData(**values)],
    )


def _encoded_object(codec, **fields):
    return codec.encode(_message(**fields))["objects"][0]["detObjCommon"]


def test_complete_time(codec):
    decoded = codec.decode(_sdsm())
    assert decoded.timestamp == TIME
    assert decoded.objects[0].detection_time == (
        TIME - datetime.timedelta(milliseconds=100))


@pytest.mark.parametrize("second, expected", [
    (59999, datetime.datetime(2026, 12, 31, 23, 59, 59, 999000)),
    (60000, datetime.datetime(2027, 1, 1)),
    (60999, datetime.datetime(2027, 1, 1, 0, 0, 0, 999000)),
])
def test_leap_second_rolls_into_the_next_minute(codec, second, expected):
    assert codec.decode(
        _sdsm({**STAMP, "second": second})).timestamp == expected


@pytest.mark.parametrize("changes", [
    {"year": 0}, {"month": 0}, {"day": 0}, {"hour": 31}, {"minute": 60},
    {"second": 65535}, {"second": 61000}, {"hour": 24},
    {"month": 2, "day": 30},
])
def test_unavailable_time_keeps_the_objects(codec, changes):
    decoded = codec.decode(_sdsm({**STAMP, **changes}))
    assert decoded.timestamp is None
    assert decoded.objects[0].detection_time is None
    assert decoded.objects[0].position == (1.0, 2.0)


@pytest.mark.parametrize("missing", [*STAMP, None])
def test_missing_time_field(codec, missing):
    stamp = {
        name: value for name, value in STAMP.items()
        if missing is not None and name != missing
    }
    assert codec.decode(_sdsm(stamp)).timestamp is None


def test_unavailable_speed_and_heading_decode_to_none(codec):
    item, = codec.decode(_sdsm(speed=8191, heading=28800)).objects
    assert item.velocity is None and item.heading is None
    item, = codec.decode(_sdsm(speed=8190, heading=28799)).objects
    assert item.velocity == pytest.approx(163.8)
    assert item.heading == pytest.approx(359.9875)


@pytest.mark.parametrize("value", [
    None, math.nan, math.inf, -math.inf, -1.0,
])
def test_unusable_speed_and_heading_encode_as_unavailable(codec, value):
    item = _encoded_object(codec, velocity=value, heading=value)
    assert (item["speed"], item["heading"]) == (8191, 28800)


@pytest.mark.parametrize("velocity, speed", [
    (0.0, 0), (10.0, 500), (163.8, 8190), (163.82, 8191), (500.0, 8191),
])
def test_encode_speed(codec, velocity, speed):
    assert _encoded_object(codec, velocity=velocity)["speed"] == speed


@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_non_finite_position_is_rejected(codec, value):
    with pytest.raises(ValueError, match=r"^objects\[0\] position"):
        codec.encode(_message(position=(1.0, value)))
    with pytest.raises(ValueError, match="^position"):
        codec.encode(_message(vehicle_position=(value, 127.0)))


def test_time_is_required_to_encode(codec):
    with pytest.raises(ValueError, match="^timestamp"):
        codec.encode(_message(timestamp=None))
    with pytest.raises(ValueError, match="detection_time"):
        codec.encode(_message(detection_time=None))
