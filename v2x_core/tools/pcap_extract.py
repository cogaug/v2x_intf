"""Extract SAE J2735 messages from a field capture pcap.

Usage:
    python -m v2x_core.tools.pcap_extract logs/20261201-1237.pcap
    python -m v2x_core.tools.pcap_extract CAP.pcap --jsonl out.jsonl
    python -m v2x_core.tools.pcap_extract CAP.pcap --no-decode --limit 1000

Each UDP datagram is treated as one capture record (see v2x_core.protocol.wsmp).
A summary of (PSID, signed, messageId, type) counts is printed; with --jsonl
every decoded message is also written as one JSON line.
"""

import argparse
import collections
import datetime
import json
import struct
import sys
from typing import Iterator, Optional, Tuple

from v2x_core.protocol.wsmp import WsmpError, parse_capture_record

_PCAP_MAGIC = {
    b"\xd4\xc3\xb2\xa1": ("<", 1e-6),
    b"\xa1\xb2\xc3\xd4": (">", 1e-6),
    b"\x4d\x3c\xb2\xa1": ("<", 1e-9),
    b"\xa1\xb2\x3c\x4d": (">", 1e-9),
}
_LINKTYPE_ETHERNET = 1
_LINKTYPE_RAW = 101
_LINKTYPE_IPV4 = 228


class PcapError(ValueError):
    """Raised for unsupported or malformed pcap files."""


def iter_udp_payloads(
    path: str, port: Optional[int] = None
) -> Iterator[Tuple[float, bytes]]:
    """Yield (timestamp, UDP payload) for IPv4/UDP packets in a classic pcap."""
    with open(path, "rb") as stream:
        header = stream.read(24)
        if len(header) < 24 or header[:4] not in _PCAP_MAGIC:
            raise PcapError(
                f"{path}: not a classic pcap file (pcapng is not supported)"
            )
        endian, ts_unit = _PCAP_MAGIC[header[:4]]
        linktype = struct.unpack(endian + "I", header[20:24])[0] & 0x0FFFFFFF
        if linktype == _LINKTYPE_ETHERNET:
            link_len = 14
        elif linktype in (_LINKTYPE_RAW, _LINKTYPE_IPV4):
            link_len = 0
        else:
            raise PcapError(f"{path}: unsupported link type {linktype}")
        record = struct.Struct(endian + "IIII")
        while True:
            rec = stream.read(16)
            if len(rec) < 16:
                return
            ts_sec, ts_frac, incl_len, _ = record.unpack(rec)
            packet = stream.read(incl_len)
            payload = _udp_payload(packet, link_len, port)
            if payload is not None:
                yield ts_sec + ts_frac * ts_unit, payload


def _udp_payload(packet: bytes, link_len: int, port: Optional[int]):
    if link_len and packet[12:14] != b"\x08\x00":
        return None
    ip = link_len
    if len(packet) < ip + 20 or packet[ip] >> 4 != 4 or packet[ip + 9] != 17:
        return None
    udp = ip + (packet[ip] & 0x0F) * 4
    if len(packet) < udp + 8:
        return None
    if port is not None:
        dst_port = (packet[udp + 2] << 8) | packet[udp + 3]
        if dst_port != port:
            return None
    udp_len = (packet[udp + 4] << 8) | packet[udp + 5]
    return packet[udp + 8:udp + max(udp_len, 8)]


def _to_json(value):
    if isinstance(value, (bytes, bytearray)):
        return value.hex()
    if isinstance(value, dict):
        return {k: _to_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_json(v) for v in value]
    return value


def extract(path, codec=None, port=None, limit=None, jsonl=None):
    """Return Counters (messages, errors) for a capture file.

    codec: SaeJ2735Codec, or None to skip ASN.1 decoding (type is then None).
    jsonl: writable text stream for per-message JSON lines, or None.
    """
    messages = collections.Counter()
    errors = collections.Counter()
    for index, (ts, record) in enumerate(iter_udp_payloads(path, port)):
        if limit is not None and index >= limit:
            break
        try:
            frame = parse_capture_record(record)
            message_id = frame.message_id
        except WsmpError as exc:
            errors[f"wsmp: {exc}"] += 1
            continue
        type_name, value = None, None
        if codec is not None:
            try:
                _, (type_name, value) = codec.decode_frame(frame.payload)
            except Exception as exc:  # pycrate raises many exception types
                errors[f"decode id {message_id}: {str(exc)[:80]}"] += 1
                continue
            if isinstance(value, (bytes, bytearray)):
                type_name = None  # open type not in the ASN.1 table
        messages[(frame.psid, frame.signed, message_id, type_name)] += 1
        if jsonl is not None:
            jsonl.write(json.dumps({
                "time": datetime.datetime.fromtimestamp(
                    ts, datetime.timezone.utc).isoformat(),
                "psid": frame.psid,
                "signed": frame.signed,
                "message_id": message_id,
                "type": type_name,
                "value": _to_json(value) if value is not None
                else frame.payload.hex(),
            }) + "\n")
    return messages, errors


def format_summary(messages, errors) -> str:
    lines = [f"{'count':>8}  {'psid':<8} {'signed':<6} {'id':>5}  type"]
    for (psid, signed, message_id, type_name), count in messages.most_common():
        lines.append(
            f"{count:>8}  {psid:<8} {'yes' if signed else 'no':<6} "
            f"{message_id:>5}  {type_name or '-'}"
        )
    total = sum(messages.values())
    lines.append(f"{total:>8}  messages")
    if errors:
        lines.append(f"{sum(errors.values()):>8}  errors")
        for reason, count in errors.most_common(10):
            lines.append(f"{count:>8}    {reason}")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("pcap")
    parser.add_argument("--port", type=int, help="only UDP packets to this port")
    parser.add_argument("--limit", type=int, help="stop after N datagrams")
    parser.add_argument("--jsonl", help="write each message as a JSON line")
    parser.add_argument("--no-decode", action="store_true",
                        help="skip ASN.1 decoding (WSMP/1609.2 only)")
    parser.add_argument("--asn1-dir", help="SAE ASN.1 module directory")
    args = parser.parse_args(argv)

    codec = None
    if not args.no_decode:
        from v2x_core.protocol.saej2735 import SaeJ2735Codec
        codec = SaeJ2735Codec(args.asn1_dir)

    out = open(args.jsonl, "w", encoding="utf-8") if args.jsonl else None
    try:
        messages, errors = extract(args.pcap, codec, args.port, args.limit, out)
    finally:
        if out is not None:
            out.close()
    print(format_summary(messages, errors))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
