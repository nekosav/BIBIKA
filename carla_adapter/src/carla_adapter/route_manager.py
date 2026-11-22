"""TCP route server independent of CARLA's synchronous physics loop."""
from __future__ import annotations

import socket
import threading
from dataclasses import dataclass

from .route_protocol import ACK, decode_ack, encode_route, recv_exact


class RouteError(Exception):
    def __init__(self, code: int, detail: str):
        super().__init__(detail)
        self.code = code
        self.detail = detail


@dataclass(frozen=True)
class Route:
    route_id: int
    points: tuple[tuple[float, float], ...]
    generation: int


class RouteManager:
    def __init__(self, host: str, port: int, max_points: int = 1000,
                 ack_timeout: float = 3.0):
        self.host = host
        self.port = port
        self.max_points = max_points
        self.ack_timeout = ack_timeout
        self.lock = threading.Lock()
        self.changed = threading.Event()
        self._route: Route | None = None
        self._generation = 0
        self._status = 'empty'
        self._error: str | None = None
        self._client_connected = False

    def submit(self, route_id: int, points: tuple[tuple[float, float], ...]) -> dict:
        # Validate before publishing. HTTP model guarantees finite coordinates.
        if len(points) < 2:
            raise RouteError(422, 'Route must have at least 2 points')
        if len(points) > self.max_points:
            raise RouteError(422, f'Route exceeds max {self.max_points} points')
        encode_route(route_id, points)
        with self.lock:
            if self._route is not None and route_id == self._route.route_id:
                if points == self._route.points:
                    return self._snapshot_locked()  # idempotent retry
                raise RouteError(409, 'route_id already used for different geometry')
            self._generation += 1
            self._route = Route(route_id, points, self._generation)
            self._status = 'pending'
            self._error = None
            snapshot = self._snapshot_locked()
            self.changed.set()
            return snapshot

    def _snapshot_locked(self) -> dict:
        return {
            'route_id': self._route.route_id if self._route else None,
            'point_count': len(self._route.points) if self._route else 0,
            'status': self._status,
            'controller_connected': self._client_connected,
            'error': self._error,
        }

    def status(self) -> dict:
        with self.lock:
            return self._snapshot_locked()

    def can_resume(self) -> bool:
        with self.lock:
            return self._route is None or self._status in ('ready', 'active')

    def mark_active(self):
        with self.lock:
            if self._route is not None and self._status == 'ready':
                self._status = 'active'

    def mark_stopped(self):
        with self.lock:
            if self._status == 'active':
                self._status = 'ready'

    def _disconnect(self):
        with self.lock:
            self._client_connected = False
            if self._route is not None and self._status in ('transferring', 'ready', 'active'):
                self._status = 'pending'
                self._error = 'TCP controller disconnected; waiting to resend'
        self.changed.set()

    def _connection(self, sock: socket.socket, stop: threading.Event):
        sent_generation = -1
        sock.settimeout(self.ack_timeout)
        with self.lock:
            self._client_connected = True
            if self._route is not None:
                self._status = 'pending'
                self.changed.set()
        try:
            while not stop.is_set():
                with self.lock:
                    route = self._route
                if route is None or route.generation == sent_generation:
                    self.changed.wait(0.1)
                    self.changed.clear()
                    continue
                with self.lock:
                    if self._route != route:
                        continue
                    self._status = 'transferring'
                    self._error = None
                try:
                    sock.sendall(encode_route(route.route_id, route.points))
                    response = recv_exact(sock, ACK.size)
                    accepted = decode_ack(response, route.route_id)
                except (OSError, ValueError, ConnectionError) as exc:
                    with self.lock:
                        if self._route == route:
                            self._status = 'failed'
                            self._error = str(exc)
                    break
                with self.lock:
                    if self._route != route:
                        # Newer route was submitted while awaiting ACK.
                        continue
                    self._status = 'ready' if accepted else 'failed'
                    self._error = None if accepted else 'Controller rejected route'
                sent_generation = route.generation
                if not accepted:
                    # Keep stream alive for subsequent route submissions.
                    continue
        finally:
            self._disconnect()

    def serve(self, stop: threading.Event):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self.host, self.port))
            server.listen(1)
            server.settimeout(0.2)
            print(f'Route TCP server listening on {self.host}:{self.port}', flush=True)
            while not stop.is_set():
                try:
                    client, addr = server.accept()
                except socket.timeout:
                    continue
                with client:
                    print(f'Route controller connected: {addr}', flush=True)
                    self._connection(client, stop)
