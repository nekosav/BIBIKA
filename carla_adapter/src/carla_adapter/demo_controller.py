"""Example UDP speed controller plus TCP route receiver (1000x2 fixed buffer)."""
import argparse
import math
import socket
import threading
import time

from .protocol import Control, decode_state, encode_command
from .route_protocol import (HEADER, POINT, MAGIC, encode_ack, recv_exact)


class RouteBuffer:
    """Fixed-size [max_points, 2] storage, only first point_count valid."""
    def __init__(self, max_points: int = 1000):
        self.capacity = max_points
        self.points = [[0.0, 0.0] for _ in range(max_points)]
        self.count = 0
        self.route_id = None
        self.lock = threading.Lock()

    def install(self, route_id, points):
        if not 2 <= len(points) <= self.capacity:
            return False
        if not all(math.isfinite(x) and math.isfinite(y) for x, y in points):
            return False
        with self.lock:
            for i, (x, y) in enumerate(points):
                self.points[i][0], self.points[i][1] = x, y
            self.count = len(points)
            self.route_id = route_id
        return True


def route_listener(host: str, port: int, route_buffer: RouteBuffer, stop: threading.Event):
    while not stop.is_set():
        try:
            sock = socket.create_connection((host, port), timeout=2.0)
            print(f'Connected to route TCP {host}:{port}', flush=True)
            with sock:
                sock.settimeout(1.0)
                while not stop.is_set():
                    try:
                        header = recv_exact(sock, HEADER.size)
                    except socket.timeout:
                        continue
                    magic, route_id, count = HEADER.unpack(header)
                    if magic != MAGIC or count > route_buffer.capacity or count < 2:
                        # Invalid frames cannot be safely resynchronized.
                        if magic == MAGIC:
                            sock.sendall(encode_ack(route_id, False))
                        break
                    payload = recv_exact(sock, count * POINT.size)
                    points = tuple(POINT.unpack_from(payload, i * POINT.size) for i in range(count))
                    accepted = route_buffer.install(route_id, points)
                    sock.sendall(encode_ack(route_id, accepted))
                    print(f'Route id={route_id}, points={count}, accepted={accepted}', flush=True)
        except (OSError, ConnectionError) as exc:
            if not stop.is_set():
                print(f'Route TCP reconnect: {exc}', flush=True)
                stop.wait(1.0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--target-speed', type=float, default=5.0, help='m/s')
    p.add_argument('--state-port', type=int, default=25000)
    p.add_argument('--control-port', type=int, default=25001)
    p.add_argument('--route-host', default='127.0.0.1')
    p.add_argument('--route-port', type=int, default=25002)
    p.add_argument('--max-route-points', type=int, default=1000)
    args = p.parse_args()
    route_buffer = RouteBuffer(args.max_route_points)
    stop = threading.Event()
    receiver = threading.Thread(target=route_listener, args=(args.route_host, args.route_port, route_buffer, stop), daemon=True)
    receiver.start()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', args.state_port))
    rx.settimeout(0.5)
    print('Demo controller ready; listening for UDP state', flush=True)
    try:
        while not stop.is_set():
            try:
                data, addr = rx.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                frame, sim_t, x, y, yaw, vx, vy, speed = decode_state(data)
            except ValueError:
                continue
            if not math.isfinite(speed):
                continue
            error = args.target_speed - speed
            cmd = Control(min(0.6, max(0.0, 0.3 * error)), 0.0,
                          min(1.0, max(0.0, -0.4 * error)))
            tx.sendto(encode_command(int(frame), cmd), (addr[0], args.control_port))
            if int(frame) % 20 == 0:
                with route_buffer.lock:
                    route_id, count = route_buffer.route_id, route_buffer.count
                print(f'frame={int(frame)} speed={speed:.2f} m/s route={route_id} points={count}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        rx.close()
        tx.close()
        receiver.join(timeout=2)


if __name__ == '__main__':
    main()
