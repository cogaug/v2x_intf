"""Adapters between ROS Negotiation messages and the core NegotiationData.

ROS "unavailable" values: required_path_time, v and dt negative (-1.0 on
receive).
"""

from v2x_intf_msg.msg import Negotiation, Required

from v2x_core.protocol.negotiation import NegotiationData, RequiredData
from v2x_intf_pkg.ros.situation_adapter import (
    _non_negative,
    _or,
    _path_from_ros,
    _path_to_ros,
)


def negotiation_from_ros(message: Negotiation) -> NegotiationData:
    """Convert a ROS Negotiation message to the core dataclass."""
    if not isinstance(message, Negotiation):
        raise TypeError("message must be Negotiation")
    return NegotiationData(
        vehicle_id=message.vehicle_id,
        time=list(message.vehicle_time),
        required_actions=[
            RequiredData(
                current_situation=item.current_situation,
                vehicle_id=item.vehicle_id,
                required_state=item.required_state,
                target_path=_path_from_ros(item.required_target_path),
                path_time=_non_negative(item.required_path_time),
            )
            for item in message.required_action
        ],
    )


def negotiation_to_ros(data: NegotiationData) -> Negotiation:
    """Convert the core dataclass to a ROS Negotiation message."""
    return Negotiation(
        vehicle_id=data.vehicle_id,
        vehicle_time=list(data.time),
        required_action=[
            Required(
                current_situation=item.current_situation,
                vehicle_id=item.vehicle_id,
                required_state=item.required_state,
                required_target_path=_path_to_ros(item.target_path),
                required_path_time=_or(item.path_time, -1.0),
            )
            for item in data.required_actions
        ],
    )
