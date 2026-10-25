"""The sole owner of CARLA synchronous ticks and VehicleControl."""
from __future__ import annotations

import argparse
import math
import socket
import time
from dataclasses import dataclass

from .protocol import Control, decode_command, encode_state


@dataclass
class Config:
    host: str = '127.0.0.1'
    carla_port: int = 2000
    state_host: str = '127.0.0.1'
    state_port: int = 25000
    control_host: str = '127.0.0.1'
    control_port: int = 25001
    dt: float = 0.05
    controller_timeout: float = 5.0
    actor_id: int | None = None
    blueprint: str = 'vehicle.tesla.model3'
    max_steps: int = 0


def get_state(actor, snapshot) -> bytes:
    transform = actor.get_transform()
    vel = actor.get_velocity()
    return encode_state(
        snapshot.frame, snapshot.timestamp.elapsed_seconds,
        transform.location.x, transform.location.y,
        math.radians(transform.rotation.yaw),
        vel.x, vel.y, math.hypot(vel.x, vel.y),
    )


def apply(actor, carla, cmd: Control):
    actor.apply_control(carla.VehicleControl(
        throttle=cmd.throttle, steer=cmd.steer, brake=cmd.brake, reverse=bool(cmd.reverse),
    ))


def brake(actor, carla):
    apply(actor, carla, Control(0.0, 0.0, 1.0, 0.0))


def run(config: Config):
    import carla  # Keep protocol tests independent of CARLA installation.

    if not (0.001 <= config.dt <= 0.1):
        raise ValueError('dt must be between 0.001 and 0.1 seconds')
    if config.controller_timeout <= 0:
        raise ValueError('controller timeout must be positive')

    client = carla.Client(config.host, config.carla_port)
    client.set_timeout(15.0)
    world = client.get_world()
    previous = world.get_settings()
    if previous.synchronous_mode:
        raise RuntimeError('World already synchronous: another process may own tick(). Stop it first.')

    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    actor = None
    owned = False
    changed_settings = False
    try:
        rx.bind((config.control_host, config.control_port))
        # We receive only from localhost in this first version; bind accordingly.
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = config.dt
        settings.substepping = True
        settings.max_substep_delta_time = 0.01
        settings.max_substeps = 10
        world.apply_settings(settings)
        changed_settings = True

        if config.actor_id is not None:
            actor = world.get_actor(config.actor_id)
            if actor is None or not actor.type_id.startswith('vehicle.'):
                raise RuntimeError('Specified --actor-id is not a vehicle')
        else:
            bp = world.get_blueprint_library().find(config.blueprint)
            for transform in world.get_map().get_spawn_points():
                actor = world.try_spawn_actor(bp, transform)
                if actor is not None:
                    owned = True
                    break
            if actor is None:
                raise RuntimeError('Could not spawn a vehicle')
        actor.set_autopilot(False)
        brake(actor, carla)
        frame = world.tick(seconds=15.0)
        snapshot = world.get_snapshot()
        if snapshot.frame != frame:
            raise RuntimeError('Snapshot frame mismatch')
        print(f'CARLA connected; vehicle={actor.id}; dt={config.dt}s; frame={frame}', flush=True)
        print(f'UDP: state -> {config.state_host}:{config.state_port}; '
              f'command <- {config.control_host}:{config.control_port}', flush=True)

        steps = 0
        next_tick_at = time.monotonic()
        while config.max_steps == 0 or steps < config.max_steps:
            expected = snapshot.frame
            tx.sendto(get_state(actor, snapshot), (config.state_host, config.state_port))
            deadline = time.monotonic() + config.controller_timeout
            command = None
            while command is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'No valid controller command for frame {expected}')
                rx.settimeout(remaining)
                try:
                    packet, source = rx.recvfrom(2048)
                except socket.timeout as exc:
                    raise TimeoutError(f'Controller timeout at frame {expected}') from exc
                # Ignore unexpected peers. For remote Simulink, configure explicit firewall / auth.
                if source[0] != config.state_host:
                    continue
                command = decode_command(packet, expected)

            apply(actor, carla, command)
            next_tick_at += config.dt
            remaining = next_tick_at - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            else:
                next_tick_at = time.monotonic()
            frame = world.tick(seconds=15.0)
            snapshot = world.get_snapshot()
            if snapshot.frame != frame:
                raise RuntimeError('Snapshot frame mismatch')
            steps += 1
            if steps % 20 == 0:
                print(f'steps={steps} frame={frame} sim_t={snapshot.timestamp.elapsed_seconds:.2f}', flush=True)
    finally:
        if actor is not None and actor.is_alive:
            try:
                brake(actor, carla)
                if changed_settings:
                    # Commit brake to simulation even if the controller has disconnected.
                    world.tick(seconds=5.0)
            except Exception as exc:
                print(f'Could not commit final brake: {exc}', flush=True)
        if changed_settings:
            try:
                world.apply_settings(previous)
            except Exception as exc:
                print(f'Could not restore world settings: {exc}', flush=True)
        if owned and actor is not None:
            try:
                actor.destroy()
            except Exception as exc:
                print(f'Could not destroy spawned vehicle: {exc}', flush=True)
        rx.close()
        tx.close()


def main():
    parser = argparse.ArgumentParser(description='CARLA synchronous controller bridge')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--carla-port', type=int, default=2000)
    parser.add_argument('--state-host', default='127.0.0.1')
    parser.add_argument('--state-port', type=int, default=25000)
    parser.add_argument('--control-host', default='127.0.0.1')
    parser.add_argument('--control-port', type=int, default=25001)
    parser.add_argument('--dt', type=float, default=0.05)
    parser.add_argument('--controller-timeout', type=float, default=5.0)
    parser.add_argument('--actor-id', type=int)
    parser.add_argument('--blueprint', default='vehicle.tesla.model3')
    parser.add_argument('--max-steps', type=int, default=0)
    args = parser.parse_args()
    try:
        run(Config(**vars(args)))
    except KeyboardInterrupt:
        print('Stopped by user')
    except (RuntimeError, TimeoutError) as exc:
        parser.exit(1, f'Adapter stopped: {exc}\n')


if __name__ == '__main__':
    main()
