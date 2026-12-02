"""J2735 WAVE / ITT custom message identification and IFM envelope formatting.

Receive path: a datagram from the OBU is identified as one of
  * ITTCustomMessage (first two bytes == 254, checked first),
  * a known SAE J2735 MessageFrame (WAVE_MSG_IDS, with length validation),
  * otherwise an unknown (non-SAE) packet.

Transmit path: a payload whose first two bytes are the DSRCmsgID (an UPER
MessageFrame or an ITTCustomMessage) is wrapped in an IFM 0.7 text envelope.

Ported from cogaug/v2x_intf_lib src/v2xintf.py (commit fd8ea2c).
"""

from typing import Callable, Optional

MessageCallback = Callable[[Optional[int], Optional[str], bytes], None]

WAVE_MSG_IDS = [
    {
        "name": "BSM",
        "psid": "0020",
        "dsrc_msg_id": "20",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "MAP",
        "psid": "0082",
        "dsrc_msg_id": "18",
        "channel": "183",
        "priority": "3",
    },
    {
        "name": "SPAT",
        "psid": "0082",
        "dsrc_msg_id": "19",
        "channel": "183",
        "priority": "3",
    },
    {
        "name": "TIM",
        "psid": "0083",
        "dsrc_msg_id": "31",
        "channel": "183",
        "priority": "3",
    },
    {
        "name": "PSM",
        "psid": "0027",
        "dsrc_msg_id": "32",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "SensorDataSharingMessage",
        "psid": "8010",
        "dsrc_msg_id": "41",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "MobilityRequest",
        "psid": "BFEE",
        "dsrc_msg_id": "240",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "MobilityResponse",
        "psid": "BFEE",
        "dsrc_msg_id": "241",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "MobilityOperation",
        "psid": "BFEE",
        "dsrc_msg_id": "243",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "MobilityPath",
        "psid": "BFEE",
        "dsrc_msg_id": "242",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "TrafficControlRequest",
        "psid": "8003",
        "dsrc_msg_id": "244",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "TrafficControlMessage",
        "psid": "8003",
        "dsrc_msg_id": "245",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "EmergencyVehicleResponse",
        "psid": "8005",
        "dsrc_msg_id": "246",
        "channel": "183",
        "priority": "6",
    },
    {
        "name": "EmergencyVehicleAck",
        "psid": "8005",
        "dsrc_msg_id": "247",
        "channel": "183",
        "priority": "6",
    },
]

# Non-SAE messages defined by IT Telecom. The packet starts with a 2-byte
# big-endian msg_id (254); the rest of the payload is application-defined.
ITT_CUSTOM_MSG_IDS = [
    {
        "name": "ITTCustomMessage",
        "psid": "016792",
        "dsrc_msg_id": "254",
        "channel": "183",
        "priority": "6",
    },
]

ITT_CUSTOM_MSG_ID = 254

# UPER MessageFrame: 16 bits (extension bit + messageId), then the open-type
# length determinant (X.691 11.9): 0xxxxxxx = 1 byte (< 128), 10xxxxxx xxxxxxxx
# = 2 bytes (14-bit length). The form follows the content length, not the
# frame length. Add 2 bytes for the DSRCmsgID.
SHORT_FRAME_HEADER = 3
LONG_FRAME_HEADER = 4
MAX_MSG_SIZE = 16383


def _find_by_id(table, msg_id):
    for entry in table:
        if int(entry["dsrc_msg_id"]) == msg_id:
            return entry
    return None


def _find_by_name(table, name):
    for entry in table:
        if entry["name"] == name:
            return entry
    return None


class V2XMessage:
    """Identify received V2X datagrams and build IFM transmit envelopes."""

    def __init__(self, check_validity: bool = True, tx_mode: str = "ALT"):
        self.check_validity = check_validity
        # v2x_intf_lib uses "CONT"; the OBU requirement is not confirmed yet.
        self.tx_mode = tx_mode

    # ---- lookup -----------------------------------------------------------

    @staticmethod
    def is_valid_msg_id(msg_id: int):
        """Return the WAVE_MSG_IDS entry for an SAE message ID, or None."""
        return _find_by_id(WAVE_MSG_IDS, msg_id)

    @staticmethod
    def is_custom_msg_id(msg_id: int):
        """Return the ITT_CUSTOM_MSG_IDS entry for a custom message ID, or None."""
        return _find_by_id(ITT_CUSTOM_MSG_IDS, msg_id)

    @staticmethod
    def get_msg_info(msg_id: int):
        """Look up an SAE or ITT custom message entry by ID."""
        return _find_by_id(WAVE_MSG_IDS, msg_id) or _find_by_id(
            ITT_CUSTOM_MSG_IDS, msg_id
        )

    @staticmethod
    def get_msg_name(msg_id: int):
        info = V2XMessage.get_msg_info(msg_id)
        return info["name"] if info else None

    @staticmethod
    def find_msg_info_by_name(name: str):
        """Look up an SAE or ITT custom message entry by type name."""
        return _find_by_name(WAVE_MSG_IDS, name) or _find_by_name(
            ITT_CUSTOM_MSG_IDS, name
        )

    @staticmethod
    def is_possible_psid(msg_id: str) -> bool:
        for entry in WAVE_MSG_IDS:
            if msg_id == str(int(entry["psid"], 16)):
                return True
        return False

    # ---- validation -------------------------------------------------------

    @staticmethod
    def is_valid_msg_size(msg_vec: bytes, start_index: int, entry: bytes) -> bool:
        """Check the UPER length determinant that follows the DSRCmsgID."""
        if len(msg_vec) < SHORT_FRAME_HEADER:
            return False
        prefix = msg_vec[2]
        if prefix < 0x80:  # short form
            return prefix == len(entry[start_index + SHORT_FRAME_HEADER:])
        if prefix & 0xC0 == 0x80 and len(msg_vec) >= LONG_FRAME_HEADER:
            msg_size = (prefix & 0x3F) << 8 | msg_vec[3]
            return msg_size == len(entry[start_index + LONG_FRAME_HEADER:])
        return False  # 11xxxxxx: fragmented (> 16K), not supported

    @staticmethod
    def is_valid_msg_assuming_bsm_psid(start_index, entry: bytes) -> bool:
        if start_index < 0 or start_index >= len(entry) - 1:
            return False
        # Valid element id will exist, at max, 5 bytes after a PSID
        for i in range(start_index, min(start_index + 6, len(entry) - 1)):
            # 16-bit element id, e.g. [0x03 0x80] = 896
            if (entry[i] << 8) | entry[i + 1] == 896:
                # Valid DSRCmsgID will exist, at max, 5 bytes after element id
                for j in range(i, min(i + 6, len(entry) - 1)):
                    if (entry[j] << 8) | entry[j + 1] == 20:  # BSM
                        return True
        return False

    # ---- receive ----------------------------------------------------------

    def on_message(self, data: bytes, callback: MessageCallback) -> None:
        """Identify one received datagram and report it via callback.

        callback(msg_id, msg_name, payload):
          * ITTCustomMessage -> (254, "ITTCustomMessage", whole datagram)
          * SAE message      -> (id, name, bytes from the DSRCmsgID onward)
          * unknown          -> (None, None, whole datagram)
        Datagrams shorter than 3 bytes are dropped silently.
        """
        if callback is None:
            raise ValueError("callback must be provided")
        if not data or len(data) < 3:
            return

        # ITTCustomMessage has a unique msg_id at the start of the packet.
        msg_id = (data[0] << 8) | data[1]
        msg_info = self.is_custom_msg_id(msg_id)
        if msg_info is not None:
            callback(msg_id, msg_info["name"], data)
            return

        if self.check_validity:
            for i in range(len(data) - 3):
                msg_id = (data[i] << 8) | data[i + 1]
                msg_info = self.is_valid_msg_id(msg_id)
                if msg_info is None:
                    continue
                if i + SHORT_FRAME_HEADER >= len(data):
                    break
                msg_vec = data[i:]
                if len(msg_vec) > MAX_MSG_SIZE:
                    break
                if not self.is_valid_msg_size(msg_vec, i, data):
                    continue
                callback(msg_id, msg_info["name"], msg_vec)
                return

        callback(None, None, data)

    # ---- transmit ---------------------------------------------------------

    def pack_ifm_message(self, data: bytes, message_type: str = "Unknown") -> bytes:
        """Wrap a payload in an IFM 0.7 text envelope.

        The message entry is chosen by message_type name first, then by the
        DSRCmsgID in the first two bytes. This works for both UPER
        MessageFrames (extension bit + 15-bit messageId fill the first 16
        bits) and ITTCustomMessage (2-byte msg_id), so no ASN.1 is needed.
        """
        if not data:
            raise ValueError("pack_ifm_message requires non-empty data")
        if len(data) < 2:
            raise ValueError(
                f"pack_ifm_message requires at least 2 bytes, got {len(data)}"
            )
        msg_id = (data[0] << 8) | data[1]
        msg_info = self.find_msg_info_by_name(message_type) or self.get_msg_info(
            msg_id
        )
        if msg_info:
            name = msg_info["name"]
            psid = msg_info["psid"]
            channel = msg_info["channel"]
            priority = msg_info["priority"]
        else:
            name, psid, channel, priority = message_type, str(msg_id), "CCH", "1"
        fields = [
            "Version=0.7", f"Type={name}", f"PSID={psid}",
            f"Priority={priority}", f"TxMode={self.tx_mode}",
            f"TxChannel={channel}", "TxInterval=0", "DeliveryStart=",
            "DeliveryStop=", "Signature=False", "Encryption=False",
            f"Payload={data.hex()}",
        ]
        return ("\n".join(fields) + "\n").encode()
