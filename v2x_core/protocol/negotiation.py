"""0x0003 Negotiation: ITT custom message encoded with ITT-V2V.asn (UPER).

Shares the identifier ranges, path encoding and unit conversions of the
Situation message (see v2x_core.protocol.situation).
"""

from dataclasses import dataclass, field
from typing import List, Optional

from v2x_core.protocol.itt_custom import MSG_TYPE_NEGOTIATION, IttCustomError
from v2x_core.protocol.saej2735 import SaeJ2735Codec
from v2x_core.protocol.situation import (
    ASN1_MODULE,
    VEHICLE_ID_MAX,
    VEHICLE_STATE_MAX,
    PathPointData,
    _int32,
    _path_from_asn,
    _path_to_asn,
    _ranged,
    decode_path_time,
    encode_path_time,
)

MAX_REQUIRED_ACTIONS = 127
CURRENT_SITUATION_MAX = 65535


@dataclass
class RequiredData:
    current_situation: int
    vehicle_id: int
    required_state: int = 0
    target_path: List[PathPointData] = field(default_factory=list)
    path_time: Optional[float] = None  # s (None = unavailable)


@dataclass
class NegotiationData:
    vehicle_id: int
    time: List[int]
    required_actions: List[RequiredData] = field(default_factory=list)


class NegotiationCodec:
    """Encode NegotiationData as the ITT-V2V Negotiation (UPER) body."""

    MSG_TYPE = MSG_TYPE_NEGOTIATION
    VERSION = 1
    NAME = "Negotiation"

    def __init__(self, asn1_directory=None):
        # Compiled modules are cached: sharing with other codecs is free.
        self._asn1 = SaeJ2735Codec(asn1_directory)

    def encode(self, data: NegotiationData) -> bytes:
        if not isinstance(data, NegotiationData):
            raise TypeError("data must be NegotiationData")
        return self._asn1.encode_type(
            ASN1_MODULE, "Negotiation", _negotiation_to_asn(data)
        )

    def decode(self, body: bytes, version: int) -> NegotiationData:
        if version != self.VERSION:
            raise IttCustomError(f"unsupported Negotiation version {version}")
        value = self._asn1.decode_type(ASN1_MODULE, "Negotiation", bytes(body))
        return _negotiation_from_asn(value)


def _negotiation_to_asn(data: NegotiationData) -> dict:
    if len(data.required_actions) > MAX_REQUIRED_ACTIONS:
        raise ValueError(
            f"required_action has {len(data.required_actions)} entries"
            f" (max {MAX_REQUIRED_ACTIONS})"
        )
    return {
        "id": _ranged(data.vehicle_id, VEHICLE_ID_MAX, "vehicle_id"),
        "time": [_int32(value, "time") for value in data.time],
        "requiredAction": [
            _required_to_asn(item) for item in data.required_actions
        ],
    }


def _required_to_asn(data: RequiredData) -> dict:
    return {
        "currentSituation": _ranged(
            data.current_situation, CURRENT_SITUATION_MAX, "current_situation"
        ),
        "id": _ranged(data.vehicle_id, VEHICLE_ID_MAX, "required_vehicle_id"),
        "requiredState": _ranged(
            data.required_state, VEHICLE_STATE_MAX, "required_state"
        ),
        "targetPath": _path_to_asn(data.target_path),
        "pathTime": encode_path_time(data.path_time),
    }


def _negotiation_from_asn(value: dict) -> NegotiationData:
    return NegotiationData(
        vehicle_id=value["id"],
        time=list(value["time"]),
        required_actions=[
            RequiredData(
                current_situation=item["currentSituation"],
                vehicle_id=item["id"],
                required_state=item["requiredState"],
                target_path=_path_from_asn(item["targetPath"]),
                path_time=decode_path_time(item["pathTime"]),
            )
            for item in value["requiredAction"]
        ],
    )
