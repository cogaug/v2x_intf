"""Send/receive test node for the RecognitionEx, Situation and Negotiation
V2V topics.

Publishes test messages to /v2v/recognition_ex, /v2v/situation and
/v2v/negotiation, which v2x_intf_node sends over V2X, and subscribes to
/v2v/r_recognition_ex, /v2v/r_situation and /v2v/r_negotiation, which it
publishes for received messages.

A received message whose vehicle_time matches one this node sent (loopback,
or two OBUs with both nodes on one ROS domain) is compared field by field
within the SAE quantization; the log line says "match" or lists the
differences, with the round-trip time.

    ros2 run v2x_intf_pkg v2v_msg_test
    ros2 run v2x_intf_pkg v2v_msg_test --ros-args -p send:=false
    ros2 run v2x_intf_pkg v2v_msg_test --ros-args \
        -p period:=0.5 -p other_vehicles:=5 -p path_points:=20

Parameters: period (s), send, vehicle_id, objects (RecognitionEx objects,
1-256; 0 = do not send RecognitionEx), path_points (0-20), other_vehicles,
scenes, required_actions.
"""

import math
import time
from collections import OrderedDict
from datetime import datetime, timedelta

import rclpy
from rclpy.node import Node
from v2x_intf_msg.msg import (
    Negotiation,
    Object,
    OtherVehicle,
    Path,
    RecognitionEx,
    Required,
    Situation,
    SituationScene,
)

RECOGNITION_EX_TX = "/v2v/recognition_ex"
RECOGNITION_EX_RX = "/v2v/r_recognition_ex"
SITUATION_TX = "/v2v/situation"
SITUATION_RX = "/v2v/r_situation"
NEGOTIATION_TX = "/v2v/negotiation"
NEGOTIATION_RX = "/v2v/r_negotiation"

BASE_POSITION = (37.4979, 127.0276)  # degrees
SENT_HISTORY = 200

# Allowed difference after the round trip: SAE unit, plus float32 rounding.
TOL_POSITION = 1e-5  # deg
TOL_HEADING = 0.0125  # deg
TOL_SPEED = 0.02  # m/s
TOL_ACCEL = 0.01  # m/s^2
TOL_PATH = 0.02  # x, y (0.01 m), v (0.02 m/s), dt (0.01 s)
TOL_TIME = 0.01  # s
TOL_OFFSET = 0.1  # m, RecognitionEx object position
MAX_OBJECTS = 256


class V2VMsgTest(Node):
    """Publish test V2V messages and check the received ones."""

    def __init__(self):
        super().__init__("v2v_msg_test")
        self._period = self.declare_parameter("period", 1.0).value
        self._send = self.declare_parameter("send", True).value
        self._vehicle_id = self.declare_parameter("vehicle_id", 1).value
        self._objects = min(
            self.declare_parameter("objects", 5).value, MAX_OBJECTS)
        self._path_points = self.declare_parameter("path_points", 20).value
        self._others = self.declare_parameter("other_vehicles", 2).value
        self._scenes = self.declare_parameter("scenes", 1).value
        self._actions = self.declare_parameter("required_actions", 2).value

        self._count = 0
        # (topic, vehicle_time) -> (message, monotonic send time)
        self._sent = OrderedDict()
        self._stats = {RECOGNITION_EX_RX: [0, 0, 0],
                       SITUATION_RX: [0, 0, 0], NEGOTIATION_RX: [0, 0, 0]}

        self._pub_recognition_ex = self.create_publisher(
            RecognitionEx, RECOGNITION_EX_TX, 10)
        self._pub_situation = self.create_publisher(
            Situation, SITUATION_TX, 10)
        self._pub_negotiation = self.create_publisher(
            Negotiation, NEGOTIATION_TX, 10)
        self.create_subscription(
            RecognitionEx, RECOGNITION_EX_RX,
            lambda m: self._on_receive(
                RECOGNITION_EX_RX, RECOGNITION_EX_TX, m,
                _check_recognition_ex), 10)
        self.create_subscription(
            Situation, SITUATION_RX,
            lambda m: self._on_receive(
                SITUATION_RX, SITUATION_TX, m, _check_situation), 10)
        self.create_subscription(
            Negotiation, NEGOTIATION_RX,
            lambda m: self._on_receive(
                NEGOTIATION_RX, NEGOTIATION_TX, m, _check_negotiation), 10)
        if self._send:
            self.create_timer(self._period, self._on_timer)
        self.get_logger().info(
            f"send={self._send} period={self._period}s "
            f"vehicle_id={self._vehicle_id} objects={self._objects} "
            f"path_points={self._path_points} "
            f"other_vehicles={self._others} scenes={self._scenes} "
            f"required_actions={self._actions}")

    # ------------------------------------------------------------ sending

    def _on_timer(self):
        self._count += 1
        if self._objects > 0:
            recognition = make_recognition_ex(
                self._count, self._vehicle_id, self._objects)
            self._publish(
                self._pub_recognition_ex, RECOGNITION_EX_TX, recognition)
        situation = make_situation(
            self._count, self._vehicle_id, self._path_points,
            self._others, self._scenes)
        self._publish(self._pub_situation, SITUATION_TX, situation)
        negotiation = make_negotiation(
            self._count, self._vehicle_id, self._path_points, self._actions)
        self._publish(self._pub_negotiation, NEGOTIATION_TX, negotiation)

    def _publish(self, publisher, topic, message):
        self._sent[(topic, tuple(message.vehicle_time))] = (
            message, time.monotonic())
        while len(self._sent) > SENT_HISTORY:
            self._sent.popitem(last=False)
        self.get_logger().info(
            f"sent {topic} #{self._count} {_summary(message)}")
        publisher.publish(message)

    # ---------------------------------------------------------- receiving

    def _on_receive(self, topic, tx_topic, message, check):
        stats = self._stats[topic]
        stats[0] += 1
        line = f"recv {topic} #{stats[0]} {_summary(message)}"
        sent = self._sent.get((tx_topic, tuple(message.vehicle_time)))
        if sent is None:
            self.get_logger().info(f"{line} (not sent by this node)")
            return
        errors = []
        check(errors, sent[0], message)
        rtt = (time.monotonic() - sent[1]) * 1000.0
        if errors:
            stats[2] += 1
            self.get_logger().error(
                f"{line} rtt={rtt:.1f}ms MISMATCH: " + "; ".join(errors[:5]))
        else:
            stats[1] += 1
            self.get_logger().info(
                f"{line} rtt={rtt:.1f}ms match "
                f"(match {stats[1]}, mismatch {stats[2]})")


# -------------------------------------------------------------- test data

def now_time():
    """vehicle_time: [year, month, day, hour, minute, second, microsecond]."""
    now = datetime.now()
    return [now.year, now.month, now.day, now.hour, now.minute,
            now.second, now.microsecond]


def make_recognition_ex(n, vehicle_id, objects):
    """RecognitionEx with every field set; values change with counter n.

    SDSM carries times in ms, with object times within 1.5 s of the
    vehicle time, so the times are whole ms to come back unchanged.
    """
    now = datetime.now()
    now = now.replace(microsecond=now.microsecond // 1000 * 1000)

    def values(stamp):
        return [stamp.year, stamp.month, stamp.day, stamp.hour,
                stamp.minute, stamp.second, stamp.microsecond]

    return RecognitionEx(
        vehicle_id=vehicle_id,
        vehicle_time=values(now),
        vehicle_position=[BASE_POSITION[0] + 1e-5 * (n % 1000),
                          BASE_POSITION[1] + 1e-5 * (n % 1000)],
        vehicle_heading=(7.5 * n) % 360.0,
        object_data=[
            Object(
                detection_time=values(
                    now - timedelta(milliseconds=30 * (k % 50))),
                object_position=[3.0 * k - 20.0 + 0.1 * (n % 10),
                                 5.0 - 1.5 * k],
                object_velocity=1.5 * (k % 20) + 0.02 * (n % 10),
                object_heading=(15.0 * k + n) % 360.0,
                object_class=k % 4,
                recognition_accuracy=(n + k) % 102,
            )
            for k in range(objects)
        ],
    )


def make_path(count, seed, speed):
    return [
        Path(path=[1.5 * i + 0.01 * seed, 0.2 * i - 0.5, speed, 0.1 * i])
        for i in range(count)
    ]


def make_situation(n, vehicle_id, path_points, others, scenes):
    """Situation with every field set; values change with counter n."""
    speed = 10.0 + n % 10
    accel = (n % 41 - 20) / 10.0
    return Situation(
        vehicle_id=vehicle_id,
        vehicle_time=now_time(),
        vehicle_position=[BASE_POSITION[0] + 1e-5 * (n % 1000),
                          BASE_POSITION[1] + 1e-5 * (n % 1000)],
        vehicle_heading=(7.5 * n) % 360.0,
        vehicle_velocity=speed,
        vehicle_acceleration=accel,
        vehicle_class=n % 8,
        vehicle_state=n % 8,
        vehicle_path=make_path(path_points, n, speed),
        other_vehicles=[
            OtherVehicle(
                other_vehicle_id=(vehicle_id + 1 + k) % 128,
                other_vehicle_position=[BASE_POSITION[0] + 1e-4 * (k + 1),
                                        BASE_POSITION[1] - 1e-4 * (k + 1)],
                other_vehicle_heading=(90.0 + 10.0 * k + n) % 360.0,
                other_vehicle_velocity=5.0 + k,
                other_vehicle_acceleration=[accel, -accel],
                other_vehicle_state=(n + k) % 8,
                other_vehicle_path=make_path(path_points, n + k, 5.0 + k),
            )
            for k in range(others)
        ],
        situation_s=[
            SituationScene(
                scenario_type=(100 * n + k) % 65536,
                vehicle_taget_path=make_path(path_points, n + k, speed),
            )
            for k in range(scenes)
        ],
    )


def make_negotiation(n, vehicle_id, path_points, actions):
    """Negotiation with every field set; values change with counter n."""
    return Negotiation(
        vehicle_id=vehicle_id,
        vehicle_time=now_time(),
        required_action=[
            Required(
                current_situation=(n + k) % 65536,
                vehicle_id=(vehicle_id + 1 + k) % 128,
                required_state=(n + k) % 8,
                required_target_path=make_path(path_points, n + k, 8.0),
                required_path_time=3.0 + 0.5 * k,
            )
            for k in range(actions)
        ],
    )


# ------------------------------------------------------------- comparison

def _summary(message):
    if isinstance(message, RecognitionEx):
        return (f"id={message.vehicle_id} "
                f"objects={len(message.object_data)}")
    if isinstance(message, Situation):
        return (f"id={message.vehicle_id} "
                f"path={len(message.vehicle_path)} "
                f"others={len(message.other_vehicles)} "
                f"scenes={len(message.situation_s)}")
    return (f"id={message.vehicle_id} "
            f"required_action={len(message.required_action)}")


def _check(errors, name, sent, received, tol=0.0):
    """Append a message to errors when received differs from sent."""
    if hasattr(sent, "__len__"):
        sent, received = list(sent), list(received)
        if len(sent) != len(received):
            errors.append(f"{name}: {len(received)} items, sent {len(sent)}")
            return
        for index, (a, b) in enumerate(zip(sent, received)):
            _check(errors, f"{name}[{index}]", a, b, tol)
    elif isinstance(sent, float):
        if math.isnan(sent) != math.isnan(received) or (
                not math.isnan(sent) and abs(sent - received) > tol):
            errors.append(f"{name}: {received}, sent {sent}")
    elif sent != received:
        errors.append(f"{name}: {received}, sent {sent}")


def _check_path(errors, name, sent, received):
    if len(sent) != len(received):
        errors.append(f"{name}: {len(received)} points, sent {len(sent)}")
        return
    for index, (a, b) in enumerate(zip(sent, received)):
        _check(errors, f"{name}[{index}]", a.path, b.path, TOL_PATH)


def _check_situation(errors, sent, received):
    _check(errors, "vehicle_id", sent.vehicle_id, received.vehicle_id)
    _check(errors, "vehicle_time", sent.vehicle_time, received.vehicle_time)
    _check(errors, "vehicle_position", sent.vehicle_position,
           received.vehicle_position, TOL_POSITION)
    _check(errors, "vehicle_heading", sent.vehicle_heading,
           received.vehicle_heading, TOL_HEADING)
    _check(errors, "vehicle_velocity", sent.vehicle_velocity,
           received.vehicle_velocity, TOL_SPEED)
    _check(errors, "vehicle_acceleration", sent.vehicle_acceleration,
           received.vehicle_acceleration, TOL_ACCEL)
    _check(errors, "vehicle_class", sent.vehicle_class,
           received.vehicle_class)
    _check(errors, "vehicle_state", sent.vehicle_state,
           received.vehicle_state)
    _check_path(errors, "vehicle_path", sent.vehicle_path,
                received.vehicle_path)
    _check(errors, "other_vehicles", len(sent.other_vehicles),
           len(received.other_vehicles))
    for k, (a, b) in enumerate(zip(sent.other_vehicles,
                                   received.other_vehicles)):
        name = f"other_vehicles[{k}]."
        _check(errors, name + "id", a.other_vehicle_id, b.other_vehicle_id)
        _check(errors, name + "position", a.other_vehicle_position,
               b.other_vehicle_position, TOL_POSITION)
        _check(errors, name + "heading", a.other_vehicle_heading,
               b.other_vehicle_heading, TOL_HEADING)
        _check(errors, name + "velocity", a.other_vehicle_velocity,
               b.other_vehicle_velocity, TOL_SPEED)
        _check(errors, name + "acceleration", a.other_vehicle_acceleration,
               b.other_vehicle_acceleration, TOL_ACCEL)
        _check(errors, name + "state", a.other_vehicle_state,
               b.other_vehicle_state)
        _check_path(errors, name + "path", a.other_vehicle_path,
                    b.other_vehicle_path)
    _check(errors, "situation_s", len(sent.situation_s),
           len(received.situation_s))
    for k, (a, b) in enumerate(zip(sent.situation_s, received.situation_s)):
        name = f"situation_s[{k}]."
        _check(errors, name + "scenario_type", a.scenario_type,
               b.scenario_type)
        _check_path(errors, name + "target_path", a.vehicle_taget_path,
                    b.vehicle_taget_path)


def _check_recognition_ex(errors, sent, received):
    _check(errors, "vehicle_id", sent.vehicle_id, received.vehicle_id)
    _check(errors, "vehicle_time", sent.vehicle_time, received.vehicle_time)
    _check(errors, "vehicle_position", sent.vehicle_position,
           received.vehicle_position, TOL_POSITION)
    _check(errors, "vehicle_heading", sent.vehicle_heading,
           received.vehicle_heading, TOL_HEADING)
    _check(errors, "object_data", len(sent.object_data),
           len(received.object_data))
    for k, (a, b) in enumerate(zip(sent.object_data, received.object_data)):
        name = f"object_data[{k}]."
        _check(errors, name + "detection_time", a.detection_time,
               b.detection_time)
        _check(errors, name + "position", a.object_position,
               b.object_position, TOL_OFFSET)
        _check(errors, name + "velocity", a.object_velocity,
               b.object_velocity, TOL_SPEED)
        _check(errors, name + "heading", a.object_heading,
               b.object_heading, TOL_HEADING)
        _check(errors, name + "class", a.object_class, b.object_class)
        _check(errors, name + "accuracy", a.recognition_accuracy,
               b.recognition_accuracy)


def _check_negotiation(errors, sent, received):
    _check(errors, "vehicle_id", sent.vehicle_id, received.vehicle_id)
    _check(errors, "vehicle_time", sent.vehicle_time, received.vehicle_time)
    _check(errors, "required_action", len(sent.required_action),
           len(received.required_action))
    for k, (a, b) in enumerate(zip(sent.required_action,
                                   received.required_action)):
        name = f"required_action[{k}]."
        _check(errors, name + "current_situation", a.current_situation,
               b.current_situation)
        _check(errors, name + "vehicle_id", a.vehicle_id, b.vehicle_id)
        _check(errors, name + "required_state", a.required_state,
               b.required_state)
        _check_path(errors, name + "target_path", a.required_target_path,
                    b.required_target_path)
        _check(errors, name + "path_time", a.required_path_time,
               b.required_path_time, TOL_TIME)


def main(args=None):
    rclpy.init(args=args)
    node = V2VMsgTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
