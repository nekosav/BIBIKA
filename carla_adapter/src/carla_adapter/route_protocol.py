"""Binary route transfer protocol; TCP framing and application ACK.

Frame: <4sII header (b'RTE1', uint32 route_id, uint32 point_count)
       + point_count x <dd (x, y) in CARLA world coordinates.
Ack:   <4sIB (b'ACK1', uint32 route_id, uint8 accepted).
All numbers use little-endian byte order. TCP is a byte stream.
"""
from __future__ import annotations

import math
import struct

MAGIC = b'RTE1'
ACK_MAGIC = b'ACK1'
HEADER = struct.Struct('<4sII')
POINT = struct.Struct('<dd')
ACK = struct.Struct('<4sIB')


def encode_route(route_id: int, points: tuple[tuple[float, float], ...]) -> bytes:
    if not (0 <= route_id <= 0xFFFFFFFF):
        raise ValueError('route_id must be uint32')
    if not points:
        raise ValueError('route cannot be empty')
    output = bytearray(HEADER.pack(MAGIC, route_id, len(points)))
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError('Non-finite route point')
        output.extend(POINT.pack(x, y))
    return bytes(output)


def decode_route(payload: bytes, max_points: int = 1000):
    if len(payload) < HEADER.size:
        raise ValueError('Short route header')
    magic, route_id, count = HEADER.unpack_from(payload)
    if magic != MAGIC or not 1 <= count <= max_points:
        raise ValueError('Invalid route header')
    if len(payload) != HEADER.size + count * POINT.size:
        raise ValueError('Incorrect route size')
    points = tuple(POINT.unpack_from(payload, HEADER.size + i * POINT.size)
                   for i in range(count))
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in points):
        raise ValueError('Non-finite route coordinates')
    return route_id, points


def encode_ack(route_id: int, accepted: bool) -> bytes:
    return ACK.pack(ACK_MAGIC, route_id, 1 if accepted else 0)


def decode_ack(payload: bytes, expected_id: int) -> bool:
    if len(payload) != ACK.size:
        raise ValueError('Invalid ACK size')
    magic, route_id, accepted = ACK.unpack(payload)
    if magic != ACK_MAGIC or route_id != expected_id or accepted not in (0, 1):
        raise ValueError('Invalid ACK contents')
    return bool(accepted)


def recv_exact(sock, n: int) -> bytes:
    data = bytearray()
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError('TCP connection closed mid-message')
        data.extend(chunk)
    return bytes(data)
