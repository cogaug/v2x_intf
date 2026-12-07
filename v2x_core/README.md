# v2x_core

Reusable, ROS-independent V2X protocol and transport library used by
[`v2x_intf_pkg`](../README.md), the ROS 2 bridge in this repository.

## Architecture

- `protocol/`: official SAE J3224/J2735 compilation and WAVE codecs
- `transport/`: protocol-independent, nonblocking UDP I/O
- `tools/`: offline analysis tools (field pcap extraction)

The protocol layer uses pycrate to compile the official SAE ASN.1 module
collection at application startup. No handwritten ASN.1 schema is used.

## Use from a normal Python application

`v2x_core` has no dependency on `rclpy` or `v2x_intf_msg` and can be used on
its own:

```python
import datetime

from v2x_core.protocol import (
    DetectedObjectData,
    RecognitionCodec,
    RecognitionData,
)
from v2x_core.protocol.v2xmsg import V2XMessage
from v2x_core.transport import UdpTransport

now = datetime.datetime.now()
message = RecognitionData(
    source_id=42,
    timestamp=now,
    position=(37.5, 127.0),
    objects=[DetectedObjectData(
        detection_time=now,
        position=(10.0, 2.0),
        velocity=12.5,
        heading=90.0,
        object_class=1,
        confidence=90,
    )],
)

asn1_directory = "/path/to/official/modules"
codec = RecognitionCodec(asn1_directory=asn1_directory)
frame = codec.encode(message)
datagram = V2XMessage().pack_ifm_message(frame, "SensorDataSharingMessage")

with UdpTransport("127.0.0.1", 1516, 0) as transport:
    transport.send(datagram)
```

Install the repository in a Python environment with:

```bash
python3 -m pip install .
```

## Extract SAE messages from a field capture

Field captures (`logs/*.pcap`, UDP to port 9001) carry one radio frame per
datagram: a 29-byte capture record header, an IEEE 1609.3 WSMP frame, IEEE
1609.2 (unsecured or signed) data, the J2735 UPER MessageFrame and a 4-byte
FCS. `protocol/wsmp.py` unwraps these layers (signatures are not verified)
and `tools/pcap_extract.py` summarizes or dumps the decoded messages:

The 29-byte capture record header, at the start of the UDP payload (frame
offset 42 in the Ethernet/IPv4 captures; WSMP starts at frame offset 71):

| Offset | Size | Field | Byte order | Observed in 20261201-1237.pcap |
|---|---|---|---|---|
| 0 | 8 | default 0x00 (place of a UDP header) | - | always 0 |
| 8 | 2 | RSSI 0 (int16, dBm) | little-endian | -98 to -46 |
| 10 | 2 | RSSI 1 (int16, dBm) | little-endian | same as RSSI 0 |
| 12 | 4 | PPPP (ProSe Per-Packet Priority) | little-endian | 4, 5, 1 |
| 16 | 4 | source Layer-2 ID | big-endian | 24-bit; fixed 0x2571xx or random, changing within 5 min |
| 20 | 4 | destination Layer-2 ID | big-endian | always 0x00FFFFFF (broadcast) |
| 24 | 5 | Family ID | big-endian | always 1 |

```bash
python3 -m v2x_core.tools.pcap_extract logs/20261201-1237.pcap --port 9001
python3 -m v2x_core.tools.pcap_extract logs/20261201-1237.pcap --jsonl out.jsonl
```

`--no-decode` skips ASN.1 (WSMP/1609.2 only) and `--limit N` stops early.
Message IDs missing from the ASN.1 table (e.g. 300 in the field capture) are
reported with type `-` and written to JSONL as raw hex. Only classic pcap is
supported; convert pcapng with `editcap -F pcap`. A full JSONL dump of a
one-hour capture is several hundred MB.

## SAE J2735 ASN.1 files

The `asn1/` directory is reserved for the official SAE J2735 ASN.1
definitions used by pycrate. The licensed definitions are not included in
this repository: git ignores the `.asn` files there and tracks only
[`asn1/README.md`](asn1/README.md).

### Setup

1. Obtain the official
   [SAE J2735ASN_202409 package](https://www.sae.org/standards/j2735asn_202409-v2x-communications-message-set-dictionary-asn-file).
2. Extract the downloaded archive.
3. Copy the extracted ASN.1 files into `asn1/`.

The resulting layout should resemble:

```text
v2x_core/
|-- asn1/
    |-- J2735-MessageFrame-2024-rel-v1.1.1.asn
    |-- J3224-SensorDataSharingMessage-2024-rel-v1.1.asn
    |-- ... (all *.asn files directly under asn1/)
```

Use the J2735 version expected by the protocol implementation. SAE files are
subject to SAE International's licensing terms; verify that those terms permit
your intended use and redistribution before committing them to the repository.

The codec finds the module collection in one of two ways, in this order:

1. The `asn1_directory` argument passed to `RecognitionCodec`.
   (`V2XMessage` does not use ASN.1.)
2. `V2X_ASN1_DIR` from `v2x_core/config.py`, resolved relative to this
   package's own directory.
