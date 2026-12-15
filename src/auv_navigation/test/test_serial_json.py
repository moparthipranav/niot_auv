from serial_json import MAX_PACKET_BYTES, decode_packet, encode_packet


def test_packet_round_trips_as_newline_delimited_json():
    payload = {"type": "enable", "enabled": True}

    packet = encode_packet(payload)

    assert packet.endswith(b"\n")
    assert decode_packet(packet) == payload


def test_decode_rejects_incomplete_oversized_and_non_object_packets():
    assert decode_packet(b'{"type":"enable"}') is None
    assert decode_packet(b"[]" + b"\n") is None
    assert decode_packet(b" " * MAX_PACKET_BYTES + b"\n") is None
