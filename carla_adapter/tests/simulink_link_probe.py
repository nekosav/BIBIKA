"""Stop the CARLA adapter, then run this probe before starting carla_control.slx.

Use --wait-for-route-ack to reproduce a stopped adapter during route upload.
Use --lockstep to require a matching UDP command before advancing each frame
(or advance after the configured controller timeout).
"""

from __future__ import annotations

import argparse
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
import selectors
import socket
import sys
import time

ADAPTER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ADAPTER / 'src'))

from carla_adapter.config import Config, load_config
from carla_adapter.protocol import COMMAND, decode_command, encode_state
from carla_adapter.route_protocol import ACK, decode_ack, encode_route

ROUTE_ID = 12
POINTS = ((0.0, 0.0), (10.0, 0.0), (20.0, 10.0), (30.0, 10.0),
          (40.0, 0.0), (50.0, 0.0))


def run(args: argparse.Namespace, cfg: Config) -> int:
    started = time.monotonic()

    def log(message):
        print(f'+{time.monotonic() - started:8.3f}s  {message}', flush=True)

    route = encode_route(ROUTE_ID, POINTS)
    holding_udp = args.wait_for_route_ack
    connect_timed_out = False
    ack = bytearray()
    ack_pending = False
    ack_timed_out = False
    accepted = False
    accepted_at = None
    route_sent_at = None
    end_at = started + args.startup_timeout
    next_state_at = started
    frame = 0
    sent_at = None
    waiting_for_command = False
    counts = Counter()

    def release_udp():
        nonlocal holding_udp
        if holding_udp:
            holding_udp = False
            log('UDP state released')

    with ExitStack() as stack:
        poll = stack.enter_context(selectors.DefaultSelector())
        server = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_STREAM))
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((cfg.route_host, cfg.route_port))
        server.listen(1)
        tx = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        rx = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        rx.bind((cfg.control_bind_host, cfg.control_port))
        state_target = (cfg.state_host, cfg.state_port)
        poll.register(server, selectors.EVENT_READ, 'connect')
        poll.register(rx, selectors.EVENT_READ, 'command')
        log(f'TCP route listener {server.getsockname()}, UDP command listener {rx.getsockname()}')
        log(f'UDP state target {state_target}, mode {"lockstep" if args.lockstep else "paced"}')
        if holding_udp:
            log('UDP state held until route ACK or TCP deadline')
        log('Start the Simulink model now')

        while True:
            now = time.monotonic()
            if now >= end_at:
                if route_sent_at is not None or not holding_udp:
                    break
                connect_timed_out = True
                log('TCP connection timeout while UDP state was held')
                release_udp()
                end_at = now + args.observe

            if ack_pending and not ack_timed_out and now >= route_sent_at + cfg.route_ack_timeout:
                ack_timed_out = True
                log(f'TCP ACK timeout for route {ROUTE_ID} ({len(ack)}/{ACK.size} bytes received)')
                release_udp()

            if not holding_udp and waiting_for_command and now >= sent_at + cfg.controller_timeout:
                waiting_for_command = False
                if route_sent_at is None:
                    counts['startup timeouts'] += 1
                    if counts['startup timeouts'] == 1 or args.trace:
                        log(f'UDP command timeout for frame {frame} while waiting for TCP connection')
                else:
                    counts['timeouts'] += 1
                    log(f'UDP command timeout for frame {frame}')

            if not holding_udp and not waiting_for_command and now >= next_state_at:
                frame += 1
                state = encode_state(frame, (frame - 1) * cfg.dt, 0, 0, 0, 0, 0, 0, yaw_rate=0)
                tx.sendto(state, state_target)
                sent_at = time.monotonic()
                next_state_at = sent_at + cfg.dt
                waiting_for_command = args.lockstep
                if frame == 1 or args.trace:
                    log(f'UDP state sent frame={frame} bytes={len(state)}')

            deadlines = [end_at]
            if ack_pending and not ack_timed_out:
                deadlines.append(route_sent_at + cfg.route_ack_timeout)
            if waiting_for_command:
                deadlines.append(sent_at + cfg.controller_timeout)
            elif not holding_udp:
                deadlines.append(next_state_at)

            for key, _ in poll.select(max(0.0, min(deadlines) - time.monotonic())):
                if key.data == 'connect':
                    client, peer = server.accept()
                    stack.enter_context(client)
                    poll.unregister(server)
                    server.close()
                    recovered = ' after UDP release' if connect_timed_out else ''
                    log(f'TCP controller connected{recovered} from {peer}')
                    client.settimeout(cfg.route_ack_timeout)
                    client.sendall(route)
                    route_sent_at = time.monotonic()
                    end_at = route_sent_at + cfg.route_ack_timeout + args.observe
                    ack_pending = True
                    poll.register(client, selectors.EVENT_READ, 'ack')
                    log(f'TCP route sent id={ROUTE_ID} points={len(POINTS)} bytes={len(route)}')

                elif key.data == 'ack':
                    client = key.fileobj
                    chunk = client.recv(ACK.size - len(ack))
                    if chunk:
                        ack.extend(chunk)
                        log(f'TCP ACK bytes received {len(ack)}/{ACK.size}')
                        if len(ack) < ACK.size:
                            continue
                        try:
                            accepted = decode_ack(ack, ROUTE_ID)
                            log(f'TCP {"late " if ack_timed_out else ""}ACK route={ROUTE_ID} accepted={accepted}')
                        except ValueError as exc:
                            log(f'TCP invalid ACK ({exc}), hex={ack.hex()}')
                        if accepted:
                            accepted_at = time.monotonic()
                            end_at = accepted_at + args.observe
                    else:
                        log(f'TCP closed before complete ACK ({len(ack)}/{ACK.size} bytes)')
                    ack_pending = False
                    poll.unregister(client)
                    release_udp()

                else:
                    data, peer = rx.recvfrom(65535)
                    counts['received'] += 1
                    if len(data) != COMMAND.size:
                        result, detail = 'invalid', f'bytes={len(data)}, expected {COMMAND.size}'
                    else:
                        echoed, throttle, steer, brake = COMMAND.unpack(data)
                        detail = (f'frame={echoed:g} wanted={frame} throttle={throttle:g} '
                                  f'steer={steer:g} brake={brake:g} from {peer}')
                        # Use the adapter's decoder for frame and control validation.
                        if decode_command(data, frame) is not None and frame > 0:
                            waiting_for_command = False
                            result = ('matched after ACK' if accepted_at is not None and sent_at >= accepted_at
                                      else 'matched before ACK')
                            detail += f' latency={(time.monotonic() - sent_at) * 1000:.1f} ms'
                        elif 1 <= echoed < frame and echoed.is_integer() and decode_command(data, int(echoed)) is not None:
                            result = 'stale'
                        else:
                            result = 'invalid'
                    counts[result] += 1
                    if counts[result] == 1 or args.trace:
                        log(f'UDP command {result} {detail}')

    if route_sent_at is None:
        log('No TCP connection. Check that RouteReceiver ran and its host/port match.')
    replied_after_ack = counts['matched after ACK'] > 0
    log(f'Summary TCP ACK={"late" if accepted and ack_timed_out else accepted}; '
        f'UDP frames sent={frame}, matched before/after ACK='
        f'{counts["matched before ACK"]}/{counts["matched after ACK"]}, '
        f'stale={counts["stale"]}, invalid={counts["invalid"]}, '
        f'UDP timeouts before/after TCP connection={counts["startup timeouts"]}/{counts["timeouts"]}')
    if frame and not counts['received']:
        log('UDP received no command datagrams. Check the Simulink UDP Send block and its destination.')
    elif accepted and not replied_after_ack:
        log('No current-frame UDP command for a state sent after the TCP ACK. Use --trace to inspect frame IDs.')
    if accepted and ack_timed_out and replied_after_ack and args.wait_for_route_ack:
        log('TCP ACK arrived after UDP was released. Compare with the run that streams UDP from startup.')
    return 0 if accepted and not (connect_timed_out or ack_timed_out) and replied_after_ack else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ADAPTER / 'config.json')
    parser.add_argument('--startup-timeout', type=float, default=60.0, metavar='SECONDS',
                        help='initial TCP connection deadline (default 60 seconds)')
    parser.add_argument('--observe', type=float, default=5.0, metavar='SECONDS',
                        help='UDP observation time after ACK or a TCP deadline (default 5 seconds)')
    parser.add_argument('--wait-for-route-ack', action='store_true',
                        help='withhold UDP state until ACK or a TCP timeout, then allow recovery')
    parser.add_argument('--lockstep', action='store_true',
                        help='wait for a matching UDP command before sending the next state')
    parser.add_argument('--trace', action='store_true', help='log every UDP datagram sent or received')
    args = parser.parse_args()
    if not (0 < args.startup_timeout < float('inf') and 0 < args.observe < float('inf')):
        parser.error('timeouts must be positive and finite')
    try:
        return run(args, load_config(args.config))
    except (OSError, ValueError) as exc:
        print(f'Probe error: {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    sys.exit(main())
