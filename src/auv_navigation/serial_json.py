"""Line-delimited JSON packets for the Jetson/Raspberry Pi UART links."""
import json

MAX_PACKET_BYTES = 4096


def encode_packet(payload: dict) -> bytes:
    packet = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"
    if len(packet) > MAX_PACKET_BYTES:
        raise ValueError(f"UART packet exceeds {MAX_PACKET_BYTES} bytes")
    return packet


def decode_packet(raw: bytes):
    if not raw.endswith(b"\n") or len(raw) > MAX_PACKET_BYTES:
        return None
    try:
        packet = json.loads(raw.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None
    return packet if isinstance(packet, dict) else None
