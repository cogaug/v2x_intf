"""Adapters between ROS messages and the ROS-independent core model.

The SDSM sourceID is four raw bytes (unsigned in the core model), while the
ROS vehicle_id is int32. Both sides carry the same 32 bits: a sourceID of
0x80000000 or more is a negative vehicle_id, and the reverse when sending.

"Unavailable" (None in the core model) in received messages: object_velocity
and object_heading are -1.0, vehicle_time and detection_time are seven zeros.
When sending, a negative or NaN velocity or heading is unavailable; the times
are required, so zeros are rejected.
"""

import datetime
from typing import Optional

from v2x_intf_msg.msg import Object, Recognition, RecognitionEx

from v2x_core.protocol import DetectedObjectData, RecognitionData


def recognition_from_ros(message: Recognition) -> RecognitionData:
    """Convert a ROS Recognition message to the core dataclass."""
    if not isinstance(message, Recognition):
        raise TypeError("message must be Recognition")
    return _recognition_fields(message)


def recognition_ex_from_ros(message: RecognitionEx) -> RecognitionData:
    """Convert a ROS RecognitionEx message (with vehicle_heading)."""
    if not isinstance(message, RecognitionEx):
        raise TypeError("message must be RecognitionEx")
    data = _recognition_fields(message)
    if message.vehicle_heading >= 0:
        data.heading = message.vehicle_heading
    return data


def _recognition_fields(message) -> RecognitionData:
    if len(message.vehicle_time) != 7:
        raise ValueError("vehicle_time must contain seven values")
    if len(message.vehicle_position) != 2:
        raise ValueError("vehicle_position must contain latitude and longitude")

    objects = []
    for item in message.object_data:
        if len(item.detection_time) != 7:
            raise ValueError("object detection_time must contain seven values")
        if len(item.object_position) != 2:
            raise ValueError("object_position must contain two values")
        objects.append(DetectedObjectData(
            detection_time=datetime.datetime(*item.detection_time),
            position=(item.object_position[0], item.object_position[1]),
            velocity=item.object_velocity,
            heading=item.object_heading,
            object_class=item.object_class,
            confidence=item.recognition_accuracy,
        ))

    return RecognitionData(
        source_id=message.vehicle_id & 0xFFFFFFFF,
        timestamp=datetime.datetime(*message.vehicle_time),
        position=(message.vehicle_position[0], message.vehicle_position[1]),
        objects=objects,
    )


def recognition_to_ros(message: RecognitionData) -> Recognition:
    """Convert the core dataclass to a ROS Recognition message."""
    return Recognition(**_recognition_kwargs(message))


def recognition_ex_to_ros(message: RecognitionData) -> RecognitionEx:
    """Convert the core dataclass to a ROS RecognitionEx message."""
    return RecognitionEx(
        vehicle_heading=_or_unavailable(message.heading),
        **_recognition_kwargs(message),
    )


def _recognition_kwargs(message: RecognitionData) -> dict:
    objects = [
        Object(
            detection_time=_datetime_values(item.detection_time),
            object_position=list(item.position),
            object_velocity=_or_unavailable(item.velocity),
            object_heading=_or_unavailable(item.heading),
            object_class=item.object_class,
            recognition_accuracy=item.confidence,
        )
        for item in message.objects
    ]
    return dict(
        vehicle_id=_to_int32(message.source_id),
        vehicle_time=_datetime_values(message.timestamp),
        vehicle_position=list(message.position),
        object_data=objects,
    )


def _to_int32(value: int) -> int:
    return value - 0x100000000 if value >= 0x80000000 else value


def _or_unavailable(value: Optional[float]) -> float:
    return -1.0 if value is None else float(value)


def _datetime_values(value: Optional[datetime.datetime]):
    if value is None:
        return [0] * 7
    return [
        value.year,
        value.month,
        value.day,
        value.hour,
        value.minute,
        value.second,
        value.microsecond,
    ]
