"""ROS-independent recognition data and J3224 SDSM conversion."""

import datetime
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from v2x_core.protocol.itt_custom import decode_heading, encode_heading
from v2x_core.protocol.saej2735 import SaeJ2735Codec

_EQUIPMENT_TYPES = ("unknown", "rsu", "obu", "vru")
_OBJECT_TYPES = ("unknown", "vehicle", "vru", "animal")
_SPEED_UNIT = 0.02  # m/s
_SPEED_MAX = 8190
_SPEED_UNAVAILABLE = 8191


@dataclass
class DetectedObjectData:
    """Transport-neutral description of one detected object."""

    # None = unavailable. Only decode() returns a None time: SDSM needs the
    # detection time, so encode() rejects it.
    detection_time: Optional[datetime.datetime]
    position: Tuple[float, float]
    velocity: Optional[float]
    heading: Optional[float]
    object_class: int
    confidence: int


@dataclass
class RecognitionData:
    """Transport-neutral recognition message used by the SDSM codec."""

    source_id: int
    timestamp: Optional[datetime.datetime]  # None = unavailable (decode only)
    position: Tuple[float, float]
    objects: List[DetectedObjectData]
    # Sending vehicle heading in degrees (north 0, clockwise), None = n/a.
    # Not part of SDSM; carried by the ITT RecognitionEx custom message.
    heading: Optional[float] = None


class RecognitionCodec:
    """Translate ordinary Python recognition data to and from J3224 SDSM."""

    def __init__(
        self,
        equipment_type: int = 2,
        timezone_offset: int = 540,
        asn1_directory=None,
    ):
        if not 0 <= equipment_type < len(_EQUIPMENT_TYPES):
            raise ValueError("equipment_type must be between 0 and 3")
        if not -840 <= timezone_offset <= 840:
            raise ValueError("timezone_offset must be between -840 and 840")
        self._equipment_type = equipment_type
        self._timezone_offset = timezone_offset
        self._asn1 = SaeJ2735Codec(asn1_directory)
        self._send_sequence = 0

    def encode(self, message: RecognitionData) -> bytes:
        """Return a UPER J2735 MessageFrame containing a J3224 SDSM."""
        if not isinstance(message, RecognitionData):
            raise TypeError("message must be RecognitionData")
        if not 1 <= len(message.objects) <= 256:
            raise ValueError("J3224 SDSM requires between 1 and 256 objects")
        if not 0 <= int(message.source_id) <= 0xFFFFFFFF:
            raise ValueError("source_id must fit in the four-byte SDSM sourceID")
        if message.timestamp is None:
            raise ValueError("timestamp is required")
        self._check_finite(message.position, "position")

        latitude = round(float(message.position[0]) * 10_000_000)
        longitude = round(float(message.position[1]) * 10_000_000)
        if not -900_000_000 <= latitude <= 900_000_001:
            raise ValueError(f"latitude is out of range: {latitude}")
        if not -1_799_999_999 <= longitude <= 1_800_000_001:
            raise ValueError(f"longitude is out of range: {longitude}")

        sdsm = {
            "msgCnt": self._send_sequence,
            "sourceID": int(message.source_id).to_bytes(4, "big"),
            "equipmentType": _EQUIPMENT_TYPES[self._equipment_type],
            "sDSMTimeStamp": self._encode_timestamp(message.timestamp),
            "refPos": {"lat": latitude, "long": longitude},
            "refPosXYConf": {
                "semiMajor": 255,
                "semiMinor": 255,
                "orientation": 65535,
            },
            "objects": [
                self._encode_object(item, index, message.timestamp)
                for index, item in enumerate(message.objects)
            ],
        }
        self._send_sequence = (self._send_sequence + 1) % 128
        return self._asn1.encode_sdsm(sdsm)

    def _encode_timestamp(self, timestamp: datetime.datetime) -> dict:
        return {
            "year": timestamp.year,
            "month": timestamp.month,
            "day": timestamp.day,
            "hour": timestamp.hour,
            "minute": timestamp.minute,
            "second": timestamp.second * 1000 + timestamp.microsecond // 1000,
            "offset": self._timezone_offset,
        }

    def _encode_object(self, source, index, base_time):
        if source.detection_time is None:
            raise ValueError(f"objects[{index}] detection_time is required")
        # SDSM has no "unavailable" position, so the object cannot be sent.
        self._check_finite(source.position, f"objects[{index}] position")
        offset_ms = round(
            (source.detection_time - base_time).total_seconds() * 1000
        )
        object_class = self._clamp(int(source.object_class), 0, 3)
        return {
            "detObjCommon": {
                "objType": _OBJECT_TYPES[object_class],
                "objTypeCfd": self._clamp(int(source.confidence), 0, 101),
                "objectID": index,
                "measurementTime": self._clamp(offset_ms, -1500, 1500),
                "timeConfidence": "unavailable",
                "pos": {
                    "offsetX": self._clamp(
                        round(float(source.position[0]) * 10), -32767, 32767
                    ),
                    "offsetY": self._clamp(
                        round(float(source.position[1]) * 10), -32767, 32767
                    ),
                },
                "posConfidence": {
                    "pos": "unavailable",
                    "elevation": "unavailable",
                },
                "speed": self._encode_speed(source.velocity),
                "speedConfidence": "unavailable",
                "heading": encode_heading(source.heading),
                "headingConf": "unavailable",
            }
        }

    def decode(self, data) -> RecognitionData:
        """Convert a decoded SDSM dictionary or UPER MessageFrame to data."""
        if isinstance(data, bytes):
            sdsm = self._asn1.decode_sdsm(data)
        elif isinstance(data, dict):
            sdsm = data
        else:
            raise TypeError("SDSM must be encoded bytes or a decoded dictionary")

        timestamp = self._decode_timestamp(sdsm["sDSMTimeStamp"])
        objects = []
        for entry in sdsm["objects"]:
            item = entry["detObjCommon"]
            objects.append(DetectedObjectData(
                detection_time=(
                    None if timestamp is None
                    else timestamp + datetime.timedelta(
                        milliseconds=item["measurementTime"]
                    )
                ),
                position=(
                    item["pos"]["offsetX"] / 10.0,
                    item["pos"]["offsetY"] / 10.0,
                ),
                velocity=(
                    None if item["speed"] == _SPEED_UNAVAILABLE
                    else item["speed"] * _SPEED_UNIT
                ),
                heading=decode_heading(item["heading"]),
                object_class=_OBJECT_TYPES.index(item["objType"]),
                confidence=item["objTypeCfd"],
            ))

        return RecognitionData(
            source_id=int.from_bytes(sdsm["sourceID"], "big"),
            timestamp=timestamp,
            position=(
                sdsm["refPos"]["lat"] / 10_000_000.0,
                sdsm["refPos"]["long"] / 10_000_000.0,
            ),
            objects=objects,
        )

    @staticmethod
    def _decode_timestamp(stamp: dict) -> Optional[datetime.datetime]:
        """Return the DDateTime, or None unless it is a complete, valid time.

        Every DDateTime field is OPTIONAL and has "unavailable" values (year,
        month, day 0; hour 31; minute 60; second 65535). A leap second
        (60000..60999 ms) becomes the first second of the next minute.
        """
        fields = [
            stamp.get(name)
            for name in ("year", "month", "day", "hour", "minute", "second")
        ]
        if None in fields or fields[-1] > 60999:
            return None
        try:
            minute = datetime.datetime(*fields[:-1])
        except ValueError:
            return None
        return minute + datetime.timedelta(milliseconds=fields[-1])

    @staticmethod
    def _encode_speed(value: Optional[float]) -> int:
        if value is None or not math.isfinite(value):
            return _SPEED_UNAVAILABLE
        speed = round(float(value) / _SPEED_UNIT)
        return speed if 0 <= speed <= _SPEED_MAX else _SPEED_UNAVAILABLE

    @staticmethod
    def _check_finite(position, name: str) -> None:
        if not all(math.isfinite(value) for value in position):
            raise ValueError(f"{name} must be finite: {tuple(position)}")

    @staticmethod
    def _clamp(value: int, minimum: int, maximum: int) -> int:
        return max(minimum, min(maximum, value))
