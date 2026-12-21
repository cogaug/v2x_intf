"""ROS-to-UDP bridge for V2X messages."""

from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray
from v2x_intf_msg.msg import (
    Negotiation,
    Recognition,
    RecognitionEx,
    Situation,
)

from v2x_core.protocol import RecognitionCodec
from v2x_core.protocol.itt_custom import (
    RecognitionExCodec,
    decode_typed,
    encode_typed,
)
from v2x_core.protocol.negotiation import NegotiationCodec
from v2x_core.protocol.situation import SituationCodec
from v2x_core.protocol.v2xmsg import ITT_CUSTOM_MSG_ID, V2XMessage
from v2x_core.transport import UdpTransport
from v2x_intf_pkg.ros.negotiation_adapter import (
    negotiation_from_ros,
    negotiation_to_ros,
)
from v2x_intf_pkg.ros.recognition_adapter import (
    recognition_ex_from_ros,
    recognition_ex_to_ros,
    recognition_from_ros,
    recognition_to_ros,
)
from v2x_intf_pkg.ros.situation_adapter import (
    situation_from_ros,
    situation_to_ros,
)


class V2XBridgeNode(Node):
    """Publish received V2X packets and transmit subscribed ROS messages.

    An exception that leaves a callback ends rclpy.spin() and so the node.
    The callbacks therefore catch Exception, not a list of types: one bad
    message is logged and dropped, whatever the codec or rclpy raises (e.g.
    OverflowError for inf, AssertionError from a ROS message setter).
    """

    def __init__(self, remote_host: str, remote_port: int, local_port: int):
        super().__init__("v2x_bridge")

        self._transport = UdpTransport(remote_host, remote_port, local_port)
        self._v2xmsg = V2XMessage()
        self._recog_codec = RecognitionCodec()
        self._recog_publisher = self.create_publisher(
            Recognition, "v2x/r_recognition", 10
        )
        self._subscription = self.create_subscription(
            Recognition, "v2x/recognition", self._send_recognition, 10
        )
        # ITTCustomMessage: raw bytes (2-byte msg_id 254 + app-defined body).
        self._custom_publisher = self.create_publisher(
            UInt8MultiArray, "v2x/r_custom_msg", 10
        )
        self._custom_subscription = self.create_subscription(
            UInt8MultiArray, "v2x/custom_msg", self._send_custom, 10
        )
        # Typed ITTCustomMessages (msg_type in header bytes 2-3).
        # Add a type with one _add_itt_type() call.
        self._itt_codecs = {}  # msg_type -> codec
        self._itt_outputs = {}  # msg_type -> (publisher, to_ros)
        self._add_itt_type(
            RecognitionExCodec(self._recog_codec), RecognitionEx,
            "/v2v/recognition_ex", "/v2v/r_recognition_ex",
            recognition_ex_from_ros, recognition_ex_to_ros,
        )
        self._add_itt_type(
            SituationCodec(), Situation,
            "/v2v/situation", "/v2v/r_situation",
            situation_from_ros, situation_to_ros,
        )
        self._add_itt_type(
            NegotiationCodec(), Negotiation,
            "/v2v/negotiation", "/v2v/r_negotiation",
            negotiation_from_ros, negotiation_to_ros,
        )
        self._receive_timer = self.create_timer(0.01, self._receive_packets)
        self._transport.open()
        self.get_logger().info(
            f"V2X UDP bridge listening on {local_port}, "
            f"sending to {remote_host}:{remote_port}"
        )

    def _add_itt_type(self, codec, ros_type, tx_topic, rx_topic,
                      from_ros, to_ros) -> None:
        publisher = self.create_publisher(ros_type, rx_topic, 10)
        self._itt_codecs[codec.MSG_TYPE] = codec
        self._itt_outputs[codec.MSG_TYPE] = (publisher, to_ros)
        self.create_subscription(
            ros_type, tx_topic,
            lambda message: self._send_itt(codec, from_ros, message), 10,
        )

    def _send_itt(self, codec, from_ros, message) -> None:
        try:
            payload = encode_typed(codec, from_ros(message))
            self._transport.send(
                self._v2xmsg.pack_ifm_message(payload, "ITTCustomMessage")
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to send {codec.NAME}: {exc!r}")
            return
        self.get_logger().info(
            f"Sent {codec.NAME} as ITTCustomMessage "
            f"(msg_type 0x{codec.MSG_TYPE:04x}, {len(payload)} bytes)"
        )

    def _proc_itt_custom(self, data: bytes) -> bool:
        """Publish a registered typed message; False to pass it raw."""
        try:
            typed = decode_typed(data, self._itt_codecs)
            if typed is None:
                return False
            msg_type, value = typed
            publisher, to_ros = self._itt_outputs[msg_type]
            publisher.publish(to_ros(value))
        except Exception as exc:
            self.get_logger().error(
                f"Failed to publish typed ITTCustomMessage: {exc!r}"
            )
            return False
        self.get_logger().info(
            f"Published {self._itt_codecs[msg_type].NAME} from "
            f"ITTCustomMessage (msg_type 0x{msg_type:04x}, {len(data)} bytes)"
        )
        return True

    def _send_recognition(self, message: Recognition) -> None:
        try:
            wave_message = self._recog_codec.encode(
                recognition_from_ros(message)
            )
            self._transport.send(
                self._v2xmsg.pack_ifm_message(
                    wave_message, "SensorDataSharingMessage"
                )
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to send Recognition: {exc!r}")
            return
        self.get_logger().info(
            f"Sent Recognition as SensorDataSharingMessage "
            f"({len(wave_message)} bytes)"
        )

    def _send_custom(self, message: UInt8MultiArray) -> None:
        try:
            payload = bytes(message.data)
            if len(payload) < 2 or (
                (payload[0] << 8) | payload[1]
            ) != ITT_CUSTOM_MSG_ID:
                raise ValueError(
                    "ITTCustomMessage must start with 2-byte msg_id "
                    f"{ITT_CUSTOM_MSG_ID}"
                )
            self._transport.send(
                self._v2xmsg.pack_ifm_message(payload, "ITTCustomMessage")
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to send ITTCustomMessage: {exc!r}")

    def _proc_v2x_msg(self, msg_id: int, msg_name: str, data: bytes) -> None:
        if msg_id is None:
            self.get_logger().error(
                f"Discarded unknown (non-SAE) V2X packet: {len(data)} bytes"
            )
            return
        elif msg_id == ITT_CUSTOM_MSG_ID:
            if self._proc_itt_custom(data):
                return
            custom_msg = UInt8MultiArray()
            custom_msg.data = list(data)
            self._custom_publisher.publish(custom_msg)
            return
        elif msg_id == 41:  # SDSM
            try:
                recognition_msg = recognition_to_ros(
                    self._recog_codec.decode(data)
                )
                self._recog_publisher.publish(recognition_msg)
                self.get_logger().info(
                    f"Published Recognition from V2X Msg ID {msg_id} ({msg_name})"
                )
            except Exception as exc:
                self.get_logger().error(
                    f"Failed to decode Recognition message: {exc!r}"
                )

    def _receive_packets(self) -> None:
        # Bound work per timer call so a packet burst cannot starve ROS callbacks.
        for _ in range(100):
            try:
                data = self._transport.receive()
                if data is None:
                    return
                self._v2xmsg.on_message(data, self._proc_v2x_msg)

            except Exception as exc:
                self.get_logger().error(
                    f"Discarded invalid V2X packet: {exc!r}"
                )

    def destroy_node(self):
        self._transport.close()
        return super().destroy_node()
