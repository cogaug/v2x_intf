"""0x0002 Situation: ITT custom message encoded with ITT-V2V.asn (UPER).

Physical values use SAE J2735 units on the air (see v2x_core/asn1_itt).
"Unavailable" is None here; values that may not be negative are clamped to
their SAE maximum, so only None/negative turns into "unavailable".
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from v2x_core.protocol.itt_custom import (
    MSG_TYPE_SITUATION,
    IttCustomError,
    decode_heading,
    encode_heading,
)
from v2x_core.protocol.saej2735 import SaeJ2735Codec

ASN1_MODULE = "ITT_V2V"
MAX_PATH_POINTS = 20
MAX_OTHER_VEHICLES = 127

SPEED_UNIT = 0.02  # m/s
SPEED_MAX = 8190
SPEED_UNAVAILABLE = 8191
ACCEL_UNIT = 0.01  # m/s^2
ACCEL_MIN = -2000
ACCEL_MAX = 2000
ACCEL_UNAVAILABLE = 2001
PATH_COORD_UNIT = 0.01  # m
PATH_COORD_MIN = -8388608
PATH_COORD_MAX = 8388607
PATH_TIME_UNIT = 0.01  # s
PATH_TIME_MAX = 65534
PATH_TIME_UNAVAILABLE = 65535
LAT_UNIT = 1e-7  # degree
INT32_MIN = -(2 ** 31)
INT32_MAX = 2 ** 31 - 1
VEHICLE_ID_MAX = 127
VEHICLE_CLASS_MAX = 7
VEHICLE_STATE_MAX = 7
SCENARIO_TYPE_MAX = 65535

Accel2 = Tuple[Optional[float], Optional[float]]  # (longitudinal, lateral)


@dataclass
class PathPointData:
    """One path point: x, y in m, v in m/s, dt in s (None = unavailable)."""

    x: float
    y: float
    v: Optional[float] = None
    dt: Optional[float] = None


@dataclass
class OtherVehicleData:
    vehicle_id: int
    position: Tuple[float, float]  # (latitude, longitude) degrees
    heading: Optional[float] = None  # degrees, north 0, clockwise
    velocity: Optional[float] = None  # m/s
    acceleration: Accel2 = (None, None)  # m/s^2
    state: int = 0
    path: List[PathPointData] = field(default_factory=list)


@dataclass
class SituationSceneData:
    scenario_type: int
    target_path: List[PathPointData] = field(default_factory=list)


@dataclass
class SituationData:
    vehicle_id: int
    time: List[int]
    position: Tuple[float, float]  # (latitude, longitude) degrees
    heading: Optional[float] = None
    velocity: Optional[float] = None
    acceleration: Accel2 = (None, None)
    vehicle_class: int = 0
    state: int = 0
    path: List[PathPointData] = field(default_factory=list)
    other_vehicles: List[OtherVehicleData] = field(default_factory=list)
    scenes: List[SituationSceneData] = field(default_factory=list)


class SituationCodec:
    """Encode SituationData as the ITT-V2V Situation (UPER) body."""

    MSG_TYPE = MSG_TYPE_SITUATION
    VERSION = 1
    NAME = "Situation"

    def __init__(self, asn1_directory=None):
        # Compiled modules are cached: sharing with the SDSM codec is free.
        self._asn1 = SaeJ2735Codec(asn1_directory)

    def encode(self, data: SituationData) -> bytes:
        if not isinstance(data, SituationData):
            raise TypeError("data must be SituationData")
        return self._asn1.encode_type(
            ASN1_MODULE, "Situation", _situation_to_asn(data)
        )

    def decode(self, body: bytes, version: int) -> SituationData:
        if version != self.VERSION:
            raise IttCustomError(f"unsupported Situation version {version}")
        value = self._asn1.decode_type(ASN1_MODULE, "Situation", bytes(body))
        return _situation_from_asn(value)


# ---------------------------------------------------------------- encoding

def _situation_to_asn(data: SituationData) -> dict:
    if len(data.other_vehicles) > MAX_OTHER_VEHICLES:
        raise ValueError(
            f"other_vehicles has {len(data.other_vehicles)} entries"
            f" (max {MAX_OTHER_VEHICLES})"
        )
    return {
        "id": _ranged(data.vehicle_id, VEHICLE_ID_MAX, "vehicle_id"),
        "time": [_int32(value, "time") for value in data.time],
        "position": _position_to_asn(data.position),
        "heading": encode_heading(data.heading),
        "speed": encode_speed(data.velocity),
        "accel": _accel_to_asn(data.acceleration),
        "vehicleClass": _ranged(
            data.vehicle_class, VEHICLE_CLASS_MAX, "vehicle_class"
        ),
        "state": _ranged(data.state, VEHICLE_STATE_MAX, "vehicle_state"),
        "path": _path_to_asn(data.path),
        "otherVehicles": [_other_to_asn(item) for item in data.other_vehicles],
        "scenes": [
            {
                "scenarioType": _ranged(
                    scene.scenario_type, SCENARIO_TYPE_MAX, "scenario_type"
                ),
                "targetPath": _path_to_asn(scene.target_path),
            }
            for scene in data.scenes
        ],
    }


def _other_to_asn(data: OtherVehicleData) -> dict:
    return {
        "id": _ranged(data.vehicle_id, VEHICLE_ID_MAX, "other_vehicle_id"),
        "position": _position_to_asn(data.position),
        "heading": encode_heading(data.heading),
        "speed": encode_speed(data.velocity),
        "accel": _accel_to_asn(data.acceleration),
        "state": _ranged(
            data.state, VEHICLE_STATE_MAX, "other_vehicle_state"
        ),
        "path": _path_to_asn(data.path),
    }


def _position_to_asn(position) -> dict:
    latitude = round(float(position[0]) / LAT_UNIT)
    longitude = round(float(position[1]) / LAT_UNIT)
    if not -900_000_000 <= latitude <= 900_000_000:
        raise ValueError(f"latitude is out of range: {position[0]}")
    if not -1_799_999_999 <= longitude <= 1_800_000_000:
        raise ValueError(f"longitude is out of range: {position[1]}")
    return {"lat": latitude, "long": longitude}


def _accel_to_asn(acceleration) -> dict:
    return {
        "long": encode_accel(acceleration[0]),
        "lat": encode_accel(acceleration[1]),
    }


def _path_to_asn(path) -> list:
    if len(path) > MAX_PATH_POINTS:
        raise ValueError(
            f"path has {len(path)} points (max {MAX_PATH_POINTS})"
        )
    return [
        {
            "x": _path_coord(point.x, "x"),
            "y": _path_coord(point.y, "y"),
            "v": encode_speed(point.v),
            "dt": encode_path_time(point.dt),
        }
        for point in path
    ]


def _path_coord(value: float, name: str) -> int:
    coord = round(float(value) / PATH_COORD_UNIT)
    if not PATH_COORD_MIN <= coord <= PATH_COORD_MAX:
        raise ValueError(f"path {name} is out of range: {value} m")
    return coord


def _ranged(value, maximum: int, name: str) -> int:
    value = int(value)
    if not 0 <= value <= maximum:
        raise ValueError(f"{name} must be 0..{maximum}: {value}")
    return value


def _int32(value, name: str) -> int:
    value = int(value)
    if not INT32_MIN <= value <= INT32_MAX:
        raise ValueError(f"{name} does not fit in int32: {value}")
    return value


def _unavailable(value: Optional[float]) -> bool:
    return value is None or math.isnan(value)


def encode_speed(value: Optional[float]) -> int:
    """m/s to 0.02 units; None/NaN/negative = unavailable, clamp to max."""
    if _unavailable(value) or value < 0:
        return SPEED_UNAVAILABLE
    return min(round(float(value) / SPEED_UNIT), SPEED_MAX)


def encode_accel(value: Optional[float]) -> int:
    """m/s^2 to 0.01 units; None/NaN = unavailable, clamp to +-20 m/s^2."""
    if _unavailable(value):
        return ACCEL_UNAVAILABLE
    return max(ACCEL_MIN, min(round(float(value) / ACCEL_UNIT), ACCEL_MAX))


def encode_path_time(value: Optional[float]) -> int:
    """s to 0.01 units; None/NaN/negative = unavailable, clamp to max."""
    if _unavailable(value) or value < 0:
        return PATH_TIME_UNAVAILABLE
    return min(round(float(value) / PATH_TIME_UNIT), PATH_TIME_MAX)


# ---------------------------------------------------------------- decoding

def _situation_from_asn(value: dict) -> SituationData:
    return SituationData(
        vehicle_id=value["id"],
        time=list(value["time"]),
        position=_position_from_asn(value["position"]),
        heading=decode_heading(value["heading"]),
        velocity=decode_speed(value["speed"]),
        acceleration=_accel_from_asn(value["accel"]),
        vehicle_class=value["vehicleClass"],
        state=value["state"],
        path=_path_from_asn(value["path"]),
        other_vehicles=[
            OtherVehicleData(
                vehicle_id=item["id"],
                position=_position_from_asn(item["position"]),
                heading=decode_heading(item["heading"]),
                velocity=decode_speed(item["speed"]),
                acceleration=_accel_from_asn(item["accel"]),
                state=item["state"],
                path=_path_from_asn(item["path"]),
            )
            for item in value["otherVehicles"]
        ],
        scenes=[
            SituationSceneData(
                scenario_type=scene["scenarioType"],
                target_path=_path_from_asn(scene["targetPath"]),
            )
            for scene in value["scenes"]
        ],
    )


def _position_from_asn(value: dict) -> Tuple[float, float]:
    return (value["lat"] * LAT_UNIT, value["long"] * LAT_UNIT)


def _accel_from_asn(value: dict) -> Accel2:
    return (decode_accel(value["long"]), decode_accel(value["lat"]))


def _path_from_asn(points: list) -> List[PathPointData]:
    return [
        PathPointData(
            x=point["x"] * PATH_COORD_UNIT,
            y=point["y"] * PATH_COORD_UNIT,
            v=decode_speed(point["v"]),
            dt=decode_path_time(point["dt"]),
        )
        for point in points
    ]


def decode_speed(value: int) -> Optional[float]:
    return None if value == SPEED_UNAVAILABLE else value * SPEED_UNIT


def decode_accel(value: int) -> Optional[float]:
    return None if value == ACCEL_UNAVAILABLE else value * ACCEL_UNIT


def decode_path_time(value: int) -> Optional[float]:
    return None if value == PATH_TIME_UNAVAILABLE else value * PATH_TIME_UNIT
