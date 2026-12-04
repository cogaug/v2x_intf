"""Adapters between ROS Situation messages and the core SituationData.

ROS "unavailable" values: heading, velocity, v and dt negative (-1.0 on
receive); acceleration NaN.
"""

import math

from v2x_intf_msg.msg import OtherVehicle, Path, Situation, SituationScene

from v2x_core.protocol.situation import (
    OtherVehicleData,
    PathPointData,
    SituationData,
    SituationSceneData,
)


def situation_from_ros(message: Situation) -> SituationData:
    """Convert a ROS Situation message to the core dataclass."""
    if not isinstance(message, Situation):
        raise TypeError("message must be Situation")
    return SituationData(
        vehicle_id=message.vehicle_id,
        time=list(message.vehicle_time),
        position=_position(message.vehicle_position, "vehicle_position"),
        heading=_non_negative(message.vehicle_heading),
        velocity=_non_negative(message.vehicle_velocity),
        # Situation.msg has one acceleration value: longitudinal.
        acceleration=(_finite(message.vehicle_acceleration), None),
        vehicle_class=message.vehicle_class,
        state=message.vehicle_state,
        path=_path_from_ros(message.vehicle_path),
        other_vehicles=[
            _other_from_ros(item) for item in message.other_vehicles
        ],
        scenes=[
            SituationSceneData(
                scenario_type=scene.scenario_type,
                target_path=_path_from_ros(scene.vehicle_taget_path),
            )
            for scene in message.situation_s
        ],
    )


def _other_from_ros(item: OtherVehicle) -> OtherVehicleData:
    acceleration = list(item.other_vehicle_acceleration)
    if len(acceleration) != 2:
        raise ValueError(
            "other_vehicle_acceleration must contain two values"
        )
    return OtherVehicleData(
        vehicle_id=item.other_vehicle_id,
        position=_position(
            item.other_vehicle_position, "other_vehicle_position"
        ),
        heading=_non_negative(item.other_vehicle_heading),
        velocity=_non_negative(item.other_vehicle_velocity),
        acceleration=(_finite(acceleration[0]), _finite(acceleration[1])),
        state=item.other_vehicle_state,
        path=_path_from_ros(item.other_vehicle_path),
    )


def _path_from_ros(path):
    points = []
    for item in path:
        values = list(item.path)
        if len(values) != 4:
            raise ValueError("Path must contain four values: x, y, v, dt")
        x, y, v, dt = values
        points.append(PathPointData(
            x=x, y=y, v=_non_negative(v), dt=_non_negative(dt)
        ))
    return points


def _position(values, name: str):
    values = list(values)
    if len(values) != 2:
        raise ValueError(f"{name} must contain latitude and longitude")
    return (values[0], values[1])


def _non_negative(value):
    return None if math.isnan(value) or value < 0 else value


def _finite(value):
    return None if math.isnan(value) else value


def situation_to_ros(data: SituationData) -> Situation:
    """Convert the core dataclass to a ROS Situation message."""
    return Situation(
        vehicle_id=data.vehicle_id,
        vehicle_time=list(data.time),
        vehicle_position=list(data.position),
        vehicle_heading=_or(data.heading, -1.0),
        vehicle_velocity=_or(data.velocity, -1.0),
        vehicle_acceleration=_or(data.acceleration[0], math.nan),
        vehicle_class=data.vehicle_class,
        vehicle_state=data.state,
        vehicle_path=_path_to_ros(data.path),
        other_vehicles=[
            OtherVehicle(
                other_vehicle_id=item.vehicle_id,
                other_vehicle_position=list(item.position),
                other_vehicle_heading=_or(item.heading, -1.0),
                other_vehicle_velocity=_or(item.velocity, -1.0),
                other_vehicle_acceleration=[
                    _or(value, math.nan) for value in item.acceleration
                ],
                other_vehicle_state=item.state,
                other_vehicle_path=_path_to_ros(item.path),
            )
            for item in data.other_vehicles
        ],
        situation_s=[
            SituationScene(
                scenario_type=scene.scenario_type,
                vehicle_taget_path=_path_to_ros(scene.target_path),
            )
            for scene in data.scenes
        ],
    )


def _path_to_ros(points):
    return [
        Path(path=[
            point.x, point.y, _or(point.v, -1.0), _or(point.dt, -1.0)
        ])
        for point in points
    ]


def _or(value, default: float) -> float:
    return default if value is None else float(value)
