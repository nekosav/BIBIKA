"""Standalone demo controller. Start BEFORE the CARLA bridge."""
import argparse
import math
import socket

from .protocol import Control, decode_state, encode_command


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--target-speed', type=float, default=5.0, help='m/s')
    p.add_argument('--state-port', type=int, default=25000)
    p.add_argument('--control-port', type=int, default=25001)
    args = p.parse_args()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', args.state_port))
    print('Demo controller ready; listening for state', flush=True)
    try:
        while True:
            data, addr = rx.recvfrom(2048)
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
                print(f'frame={int(frame)} speed={speed:.2f} m/s', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()
        tx.close()


if __name__ == '__main__':
    main()
