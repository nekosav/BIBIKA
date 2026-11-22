import math
import socket
import threading
import time

import pytest
from fastapi.testclient import TestClient

from carla_adapter.api import build_app
from carla_adapter.engine import Shared
from carla_adapter.demo_controller import RouteBuffer
from carla_adapter.route_manager import RouteManager, RouteError
from carla_adapter.route_protocol import (
    ACK, HEADER, POINT, decode_ack, decode_route, encode_ack, encode_route, recv_exact,
)


def test_route_roundtrip():
    pts = ((10., 20.), (11., 20.4), (12., 21.2))
    payload = encode_route(12, pts)
    assert len(payload) == HEADER.size + POINT.size * 3
    assert decode_route(payload) == (12, pts)
    assert decode_ack(encode_ack(12, True), 12)
    assert not decode_ack(encode_ack(12, False), 12)
    with pytest.raises(ValueError):
        decode_ack(encode_ack(13, True), 12)
    with pytest.raises(ValueError):
        decode_route(payload[:-1])


def test_buffer_fixed_capacity_and_replaces():
    b = RouteBuffer(5)
    assert b.install(12, ((1., 2.), (3., 4.)))
    assert b.count == 2 and len(b.points) == 5
    assert b.install(13, ((5., 6.), (7., 8.), (9., 10.)))
    assert b.route_id == 13 and b.count == 3
    assert not b.install(14, ((math.nan, 2.), (1., 2.)))
    assert b.route_id == 13


def test_manager_validation_and_idempotency():
    m = RouteManager('127.0.0.1', 0, 3)
    assert m.can_resume()
    result = m.submit(1, ((1., 2.), (3., 4.)))
    assert result['status'] == 'pending'
    assert not m.can_resume()
    assert m.submit(1, ((1., 2.), (3., 4.)))['route_id'] == 1
    with pytest.raises(RouteError) as e:
        m.submit(1, ((4., 5.), (6., 7.)))
    assert e.value.code == 409
    with pytest.raises(RouteError) as e:
        m.submit(2, ((0., 0.),) * 4)
    assert e.value.code == 422


def test_http_requires_stop_and_returns_202():
    shared = Shared()
    shared.route_manager = RouteManager('127.0.0.1', 0)
    client = TestClient(build_app(shared))
    payload = {'route_id': 12, 'points': [{'x': 1, 'y': 2}, {'x': 3, 'y': 4}]}
    assert client.post('/vehicle/route', json=payload).status_code == 409
    with shared.lock:
        shared.control_enabled = False
    r = client.post('/vehicle/route', json=payload)
    assert r.status_code == 202 and r.json()['status'] == 'pending'
    assert client.get('/vehicle/route/status').json()['route_id'] == 12
    from pydantic import ValidationError
    from carla_adapter.api import RouteRequest
    with pytest.raises(ValidationError):
        RouteRequest.model_validate({**payload, 'points': [{'x': 1., 'y': math.nan}, {'x': 3, 'y': 4}]})


def test_tcp_full_transfer_and_ack():
    manager = RouteManager('127.0.0.1', 0, ack_timeout=2)
    manager.submit(12, ((10., 20.), (11., 20.4)))
    stop = threading.Event()
    # socketpair tests the actual stream handler independently of the OS port.
    left, right = socket.socketpair()
    worker = threading.Thread(target=manager._connection, args=(left, stop))
    worker.start()
    header = recv_exact(right, HEADER.size)
    magic, route_id, count = HEADER.unpack(header)
    payload = header + recv_exact(right, count * POINT.size)
    assert decode_route(payload) == (12, ((10., 20.), (11., 20.4)))
    right.sendall(encode_ack(12, True))
    deadline = time.monotonic() + 2
    while manager.status()['status'] != 'ready' and time.monotonic() < deadline:
        time.sleep(.005)
    assert manager.status()['status'] == 'ready'
    manager.mark_active()
    assert manager.status()['status'] == 'active'
    manager.mark_stopped()
    assert manager.status()['status'] == 'ready'
    stop.set()
    manager.changed.set()
    worker.join(2)
    left.close()
    right.close()
