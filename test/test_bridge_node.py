"""Bridge tests with stub ROS modules: one bad message must not end the node.

rclpy, std_msgs and v2x_intf_msg are replaced, and the ASN.1 step is a fake,
so no ROS installation or SAE module is used.
"""

import importlib
import math
import struct
import sys
import types

import pytest

from v2x_core.protocol import saej2735
from v2x_core.protocol.itt_custom import pack_itt

BRIDGE = "v2x_intf_pkg.ros.bridge_node"
ADAPTERS = [
    f"v2x_intf_pkg.ros.{name}_adapter"
    for name in ("recognition", "situation", "negotiation")
]
MESSAGES = [
    "Negotiation", "Object", "OtherVehicle", "Path", "Recognition",
    "RecognitionEx", "Required", "Situation", "SituationScene",
]
TIME = [2026, 12, 21, 10, 20, 30, 0]
SDSM_FRAME = struct.pack(">HB", 41, 5) + b"abcde"


class FakeMessage:
    """Keep fields and check vehicle_id as rosidl's generated setters do."""

    def __init__(self, **fields):
        self.__dict__.update(fields)
        assert -2**31 <= fields.get("vehicle_id", 0) < 2**31, \
            "The 'vehicle_id' field must be an integer in [-2147483648, " \
            "2147483647]"


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeLogger:
    def __init__(self):
        self.errors = []

    def info(self, text):
        pass

    def error(self, text):
        self.errors.append(text)


class FakeNode:
    def __init__(self, name):
        self.publishers = {}
        self.callbacks = {}
        self.logger = FakeLogger()

    def create_publisher(self, _type, topic, _depth):
        self.publishers[topic] = FakePublisher()
        return self.publishers[topic]

    def create_subscription(self, _type, topic, callback, _depth):
        self.callbacks[topic] = callback

    def create_timer(self, _period, callback):
        self.on_timer = callback

    def get_logger(self):
        return self.logger


class FakeTransport:
    def __init__(self, *_args):
        self.sent = []
        self.received = []

    def open(self):
        pass

    def send(self, data):
        self.sent.append(data)

    def receive(self):
        return self.received.pop(0) if self.received else None


@pytest.fixture
def ros(monkeypatch):
    """Return the bridge and adapter modules imported with stub ROS modules."""
    def module(name, **attributes):
        stub = types.ModuleType(name)
        stub.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, stub)

    module("rclpy")
    module("rclpy.node", Node=FakeNode)
    module("std_msgs")
    module("std_msgs.msg", UInt8MultiArray=type(
        "UInt8MultiArray", (FakeMessage,), {}))
    module("v2x_intf_msg")
    module("v2x_intf_msg.msg", **{
        name: type(name, (FakeMessage,), {}) for name in MESSAGES
    })
    for name in [BRIDGE, *ADAPTERS]:
        monkeypatch.delitem(sys.modules, name, raising=False)
    modules = types.SimpleNamespace(
        bridge=importlib.import_module(BRIDGE),
        recognition=importlib.import_module(ADAPTERS[0]),
        msg=sys.modules["v2x_intf_msg.msg"],
        array=sys.modules["std_msgs.msg"].UInt8MultiArray,
    )
    yield modules
    # Do not leave modules bound to the stubs for later tests.
    for name in [BRIDGE, *ADAPTERS]:
        sys.modules.pop(name, None)


@pytest.fixture
def node(ros, monkeypatch):
    codec = saej2735.SaeJ2735Codec
    monkeypatch.setattr(codec, "__init__", lambda self, _directory=None: None)
    monkeypatch.setattr(codec, "encode_sdsm", lambda self, _sdsm: SDSM_FRAME)
    monkeypatch.setattr(codec, "decode_sdsm", lambda self, _data: _sdsm())
    monkeypatch.setattr(ros.bridge, "UdpTransport", FakeTransport)
    return ros.bridge.V2XBridgeNode("127.0.0.1", 1, 2)


def _sdsm(source_id=b"\x00\x00\x00\x07", year=2026, measurement_time=0,
          speed=500, heading=1000):
    return {
        "sourceID": source_id,
        "sDSMTimeStamp": {
            "year": year, "month": 1, "day": 1,
            "hour": 0, "minute": 0, "second": 0,
        },
        "refPos": {"lat": 375000000, "long": 1270000000},
        "objects": [{"detObjCommon": {
            "objType": "vehicle",
            "objTypeCfd": 90,
            "measurementTime": measurement_time,
            "pos": {"offsetX": 10, "offsetY": 20},
            "speed": speed,
            "heading": heading,
        }}],
    }


def _recognition(ros, name="Recognition", vehicle_id=7, velocity=1.0, x=1.0):
    fields = {"vehicle_heading": 90.0} if name == "RecognitionEx" else {}
    return getattr(ros.msg, name)(
        vehicle_id=vehicle_id,
        vehicle_time=TIME,
        vehicle_position=[37.5, 127.0],
        object_data=[ros.msg.Object(
            detection_time=TIME,
            object_position=[x, 2.0],
            object_velocity=velocity,
            object_heading=0.0,
            object_class=1,
            recognition_accuracy=90,
        )],
        **fields,
    )


@pytest.mark.parametrize("name", ["recognition", "recognition_ex"])
@pytest.mark.parametrize("source_id, vehicle_id", [
    (0, 0),
    (0x7FFFFFFF, 2**31 - 1),
    (0x80000000, -2**31),
    (0xFFFFFFFF, -1),
])
def test_source_id_keeps_its_32_bits(ros, name, source_id, vehicle_id):
    ros_name = "Recognition" if name == "recognition" else "RecognitionEx"
    from_ros = getattr(ros.recognition, f"{name}_from_ros")
    to_ros = getattr(ros.recognition, f"{name}_to_ros")

    data = from_ros(_recognition(ros, ros_name, vehicle_id=vehicle_id))
    assert data.source_id == source_id
    assert to_ros(data).vehicle_id == vehicle_id


def test_received_large_source_id_is_published(node, monkeypatch):
    monkeypatch.setattr(
        saej2735.SaeJ2735Codec, "decode_sdsm",
        lambda self, _data: _sdsm(source_id=b"\xff\x00\x00\x01"),
    )
    node._transport.received = [
        SDSM_FRAME, pack_itt(1, 1, b"\x00\x00" + SDSM_FRAME),
    ]
    node.on_timer()

    expected = 0xFF000001 - 2**32
    for topic in ("v2x/r_recognition", "/v2v/r_recognition_ex"):
        messages = node.publishers[topic].messages
        assert [item.vehicle_id for item in messages] == [expected]
    assert node.logger.errors == []


@pytest.mark.parametrize("topic, name", [
    ("v2x/recognition", "Recognition"),
    ("/v2v/recognition_ex", "RecognitionEx"),
])
@pytest.mark.parametrize("value", [math.inf, math.nan])
def test_bad_position_drops_only_that_message(node, ros, topic, name, value):
    send = node.callbacks[topic]
    send(_recognition(ros, name, x=value))
    assert node._transport.sent == []
    assert len(node.logger.errors) == 1
    assert "objects[0] position must be finite" in node.logger.errors[0]

    send(_recognition(ros, name))
    assert len(node._transport.sent) == 1


@pytest.mark.parametrize("velocity", [math.inf, math.nan, -1.0])
def test_unusable_velocity_does_not_drop_the_message(node, ros, velocity):
    node.callbacks["v2x/recognition"](_recognition(ros, velocity=velocity))
    assert len(node._transport.sent) == 1
    assert node.logger.errors == []


def test_unavailable_values_are_published_as_documented(node, monkeypatch):
    monkeypatch.setattr(
        saej2735.SaeJ2735Codec, "decode_sdsm",
        lambda self, _data: _sdsm(year=0, speed=8191, heading=28800),
    )
    node._transport.received = [SDSM_FRAME]
    node.on_timer()

    assert node.logger.errors == []
    message, = node.publishers["v2x/r_recognition"].messages
    assert message.vehicle_time == [0] * 7
    item, = message.object_data
    assert item.detection_time == [0] * 7
    assert (item.object_velocity, item.object_heading) == (-1.0, -1.0)


def test_send_custom_survives_any_exception(node, ros, monkeypatch):
    def fail(_data):
        raise KeyError("unexpected")

    monkeypatch.setattr(node._transport, "send", fail)
    node.callbacks["v2x/custom_msg"](ros.array(data=[0, 254, 1]))
    assert len(node.logger.errors) == 1


def test_bad_sdsm_time_does_not_stop_the_receive_loop(node, monkeypatch):
    values = [_sdsm(year=1, measurement_time=-1), _sdsm()]
    monkeypatch.setattr(
        saej2735.SaeJ2735Codec, "decode_sdsm",
        lambda self, _data: values.pop(0),
    )
    node._transport.received = [SDSM_FRAME, SDSM_FRAME]
    node.on_timer()

    assert len(node.logger.errors) == 1
    assert len(node.publishers["v2x/r_recognition"].messages) == 1


def test_typed_message_that_ros_rejects_is_published_raw(node):
    def reject(_value):
        raise AssertionError("field out of range")

    publisher, _ = node._itt_outputs[1]
    node._itt_outputs[1] = (publisher, reject)
    datagram = pack_itt(1, 1, b"\x00\x00" + SDSM_FRAME)
    node._transport.received = [datagram]
    node.on_timer()

    assert publisher.messages == []
    raw = node.publishers["v2x/r_custom_msg"].messages
    assert [bytes(item.data) for item in raw] == [datagram]
    assert len(node.logger.errors) == 1


def test_receive_loop_survives_a_failing_publisher(node, monkeypatch):
    def fail(_message):
        raise AssertionError("rejected")

    monkeypatch.setattr(
        node.publishers["v2x/r_custom_msg"], "publish", fail)
    node._transport.received = [b"\x00\xfe\x00\x00", SDSM_FRAME]
    node.on_timer()

    assert len(node.publishers["v2x/r_recognition"].messages) == 1
    assert len(node.logger.errors) == 1
