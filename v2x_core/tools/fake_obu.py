"""Fake OBU: echo the bridge's IFM messages back as received V2X packets.

Lets the whole ROS path run without an OBU (everything but the radio):

    python3 -m v2x_core.tools.fake_obu
    ros2 run v2x_intf_pkg v2x_intf_node
    ros2 run v2x_intf_pkg v2v_msg_test

The bridge sends IFM text ("Type=...\\nPayload=<hex>\\n") to the OBU port
(default 1516). This tool takes the Payload bytes and sends them to the
bridge's local port (default 5398), as an OBU does for a received message.
So /v2v/situation comes back on /v2v/r_situation, and so on.
"""

import argparse
import socket
import sys
import time
from typing import Dict, Optional, Tuple

from v2x_core.protocol.v2xmsg import ITT_CUSTOM_MSG_ID

DEFAULT_LISTEN_PORT = 1516
DEFAULT_BRIDGE_HOST = "127.0.0.1"
DEFAULT_BRIDGE_PORT = 5398


def parse_ifm(data: bytes) -> Tuple[Dict[str, str], bytes]:
    """Return the IFM header fields and the Payload bytes."""
    fields = {}
    for line in data.decode("ascii").splitlines():
        key, sep, value = line.partition("=")
        if sep:
            fields[key.strip()] = value.strip()
    if "Payload" not in fields:
        raise ValueError("IFM message has no Payload field")
    return fields, bytes.fromhex(fields["Payload"])


def describe(fields: Dict[str, str], payload: bytes) -> str:
    text = f"{fields.get('Type', '?')} {len(payload)} B"
    if len(payload) >= 5 and (
            payload[0] << 8 | payload[1]) == ITT_CUSTOM_MSG_ID:
        msg_type = payload[2] << 8 | payload[3]
        text += f" (msg_type 0x{msg_type:04x} version {payload[4]})"
    return text


def run(listen_port: int, bridge: Tuple[str, int],
        delay: float = 0.0, count: Optional[int] = None) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("0.0.0.0", listen_port))
        print(f"fake OBU: listening on {listen_port}, "
              f"echoing payloads to {bridge[0]}:{bridge[1]}", flush=True)
        echoed = 0
        while count is None or echoed < count:
            data, sender = sock.recvfrom(65535)
            try:
                fields, payload = parse_ifm(data)
            except (UnicodeDecodeError, ValueError) as exc:
                print(f"ignored {len(data)} B from {sender[0]}: {exc}",
                      flush=True)
                continue
            if delay:
                time.sleep(delay)
            sock.sendto(payload, bridge)
            echoed += 1
            print(f"#{echoed} {describe(fields, payload)}", flush=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--listen-port", type=int,
                        default=DEFAULT_LISTEN_PORT,
                        help="port the bridge sends to (--obu-port)")
    parser.add_argument("--bridge-host", default=DEFAULT_BRIDGE_HOST)
    parser.add_argument("--bridge-port", type=int,
                        default=DEFAULT_BRIDGE_PORT,
                        help="bridge receive port (--local-port)")
    parser.add_argument("--delay", type=float, default=0.0,
                        help="seconds to wait before each echo")
    parser.add_argument("--count", type=int, default=None,
                        help="stop after this many echoes")
    options = parser.parse_args(argv)
    try:
        run(options.listen_port, (options.bridge_host, options.bridge_port),
            options.delay, options.count)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
