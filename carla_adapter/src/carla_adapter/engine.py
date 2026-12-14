"""Sole CARLA tick and vehicle command owner. REST never touches vehicle control."""
from __future__ import annotations

import math
import socket
import threading
import time
from dataclasses import dataclass
from typing import Any

from .config import Config
from .protocol import Control, decode_command, encode_state
from .map_graph import make_map_cache
from .control_requests import ControlMailbox, RequestError, apply_teleport
from .route_manager import RouteManager


@dataclass
class Shared:
    """Atomic immutable snapshots for API readers."""
    route_manager: RouteManager | None = None

    def __post_init__(self):
        self.lock = threading.Lock()
        self.state: dict | None = None
        self.status: dict = {'running': False, 'controller_connected': False}
        self.topology: dict | None = None
        self.opendrive: str | None = None
        self.control_enabled = True
        self.mailbox = ControlMailbox()

    def publish(self, state: dict, connected: bool):
        with self.lock:
            self.state = state
            self.status = {'running': True, 'controller_connected': connected,
                           'frame': state['frame'], 'actor_id': state['actor_id'],
                           'control_enabled': self.control_enabled,
                           'stopped': not self.control_enabled}

    def finish(self):
        self.mailbox.close()
        with self.lock:
            self.status = {**self.status, 'running': False, 'controller_connected': False}


def safe_brake(actor, carla):
    actor.apply_control(carla.VehicleControl(throttle=0, steer=0, brake=1))


def snapshot_state(actor, snapshot, connected: bool):
    tf = actor.get_transform()
    vel = actor.get_velocity()
    yaw_rate = math.radians(actor.get_angular_velocity().z)
    acc = actor.get_acceleration()
    cmd = actor.get_control()
    speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
    state = {
        'actor_id': actor.id, 'frame': snapshot.frame,
        'sim_time': snapshot.timestamp.elapsed_seconds, 'wall_time': time.time(),
        'position': {'x': tf.location.x, 'y': tf.location.y, 'z': tf.location.z},
        'rotation': {'pitch': tf.rotation.pitch, 'yaw': tf.rotation.yaw, 'roll': tf.rotation.roll},
        'velocity': {'x': vel.x, 'y': vel.y, 'z': vel.z},
        'acceleration': {'x': acc.x, 'y': acc.y, 'z': acc.z},
        'speed_mps': speed,
        'control': {'throttle': cmd.throttle, 'steer': cmd.steer, 'brake': cmd.brake},
        'controller_connected': connected,
    }
    state_packet = encode_state(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                                tf.location.x, tf.location.y, math.radians(tf.rotation.yaw),
                                vel.x, vel.y, math.hypot(vel.x, vel.y), yaw_rate)
    return state, state_packet


def pace_tick(start_wall: float, step_index: int, dt: float, stop: threading.Event) -> bool:
    """Wait until the earliest wall-clock instant for a simulation tick.

    step_index is the number of ticks about to be completed since start_wall.
    Returns False when shutdown is requested during the wait.
    """
    remaining = start_wall + step_index * dt - time.monotonic()
    if remaining > 0 and stop.wait(remaining):
        return False
    return not stop.is_set()


def run_loop(cfg: Config, shared: Shared, stop: threading.Event):
    import carla
    client = carla.Client(cfg.carla_host, cfg.carla_port)
    client.set_timeout(cfg.carla_timeout)
    world = client.get_world()
    previous = world.get_settings()
    if previous.synchronous_mode:
        raise RuntimeError('World is already synchronous; stop the other tick owner first')
    actor = None
    owned = False
    changed = False
    tx = rx = None
    try:
        if cfg.controller_mode != 'disabled':
            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            rx.bind((cfg.control_bind_host, cfg.control_port))
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = cfg.dt
        settings.substepping = True
        settings.max_substep_delta_time = 0.01
        settings.max_substeps = 10
        world.apply_settings(settings)
        changed = True

        labels = carla.CityObjectLabel
        obstacle_labels = (
            labels.Buildings,
            labels.Walls,
            labels.Fences,
            labels.GuardRail,
            labels.Vegetation,
            labels.Poles,
            labels.TrafficSigns,
            labels.TrafficLight,
            labels.Static,
            labels.Dynamic,
        )
        obstacle_ids = {
            obj.id
            for label in obstacle_labels
            for obj in world.get_environment_objects(label)
        }
        if obstacle_ids:
            world.enable_environment_objects(obstacle_ids, not cfg.no_buildings)

        if cfg.actor_id is not None:
            actor = world.get_actor(cfg.actor_id)
            if actor is None or not actor.type_id.startswith('vehicle.'):
                raise RuntimeError('Configured actor_id is not an existing vehicle')
        else:
            blueprint = world.get_blueprint_library().find(cfg.blueprint)
            for spawn in world.get_map().get_spawn_points():
                actor = world.try_spawn_actor(blueprint, spawn)
                if actor is not None:
                    owned = True
                    break
            if actor is None:
                raise RuntimeError('Could not spawn vehicle')
        actor.set_autopilot(False)
        safe_brake(actor, carla)
        topology, opendrive = make_map_cache(world, cfg.topology_resolution)
        if cfg.route_resolution is not None:
            topology['route_resolution_m'] = cfg.route_resolution
        with shared.lock:
            shared.topology, shared.opendrive = topology, opendrive
        # Establish a real-time origin before the first tick (including warm-up).
        start_wall = time.monotonic()
        tick_count = 0
        if cfg.realtime_limit and not pace_tick(start_wall, tick_count + 1, cfg.dt, stop):
            return
        frame = world.tick(seconds=cfg.carla_timeout)
        tick_count += 1
        snapshot = world.get_snapshot()
        if snapshot.frame != frame:
            raise RuntimeError('CARLA frame mismatch')
        shared.mailbox.ready.set()
        print(f'Vehicle {actor.id}; synchronous dt={cfg.dt}; mode={cfg.controller_mode}', flush=True)
        connected = False
        steps = 0
        resumed = False

        def handle_request(operation: str, payload: dict):
            nonlocal resumed, connected
            if operation == 'stop':
                if shared.route_manager is not None:
                    shared.route_manager.mark_stopped()
                with shared.lock:
                    shared.control_enabled = False
                safe_brake(actor, carla)
                return {'success': True, 'stopped': True}
            if operation == 'resume':
                if shared.route_manager is not None and not shared.route_manager.can_resume():
                    raise RequestError(409, 'Route is not loaded by controller yet')
                if shared.route_manager is not None:
                    shared.route_manager.mark_active()
                with shared.lock:
                    shared.control_enabled = True
                # Never reapply a command received before resume.
                resumed = True
                connected = False
                safe_brake(actor, carla)
                return {'success': True, 'control_enabled': True}
            if operation == 'teleport':
                with shared.lock:
                    enabled = shared.control_enabled
                if enabled:
                    raise RequestError(409, 'Call /vehicle/stop before teleport')
                return apply_teleport(
                    actor, carla, payload['position'], payload['rotation'], payload['reset_physics'],
                    lateral_offset=cfg.lateral_offset, longitudinal_offset=cfg.longitudinal_offset,
                    heading_offset=cfg.heading_offset,
                )
            raise RequestError(400, 'Unknown operation')

        def pump_requests():
            shared.mailbox.drain(handle_request)

        def discard_udp():
            if rx is None:
                return
            rx.setblocking(False)
            try:
                while True:
                    try:
                        rx.recvfrom(2048)
                    except BlockingIOError:
                        break
            finally:
                rx.setblocking(True)

        while not stop.is_set() and (cfg.max_steps == 0 or steps < cfg.max_steps):
            pump_requests()
            with shared.lock:
                enabled = shared.control_enabled
            if resumed:
                discard_udp()
                resumed = False
                # A freshly resumed controller must supply a NEW frame command.
                skip_controller = True
            else:
                skip_controller = False
            state, packet = snapshot_state(actor, snapshot, connected)
            state['control_enabled'] = enabled
            state['stopped'] = not enabled
            shared.publish(state, connected)
            command = None
            if tx is not None and enabled and not skip_controller:
                tx.sendto(packet, (cfg.state_host, cfg.state_port))
                # Optional mode allows live attach. Once connected, missing replies cause
                # safe braking and detach instead of stopping the entire simulation.
                wait = cfg.controller_timeout if (connected or cfg.controller_mode == 'required') else cfg.disconnected_wait
                deadline = time.monotonic() + wait
                while not stop.is_set():
                    pump_requests()
                    with shared.lock:
                        if not shared.control_enabled:
                            break
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    rx.settimeout(min(remaining, 0.02))
                    try:
                        data, addr = rx.recvfrom(2048)
                    except socket.timeout:
                        continue
                    if addr[0] != cfg.state_host:
                        continue
                    command = decode_command(data, snapshot.frame)
                    if command is not None:
                        connected = True
                        break
                if command is None:
                    with shared.lock:
                        still_enabled = shared.control_enabled
                    if cfg.controller_mode == 'required' and still_enabled:
                        raise TimeoutError(f'Controller timeout at frame {snapshot.frame}')
                    connected = False
            # Requests received during controller polling take precedence.
            pump_requests()
            with shared.lock:
                enabled = shared.control_enabled
            if not enabled or resumed:
                # Ignore even an already-received command if a stop/resume was
                # processed while waiting for this frame's controller reply.
                command = None
                discard_udp()
            # If TCP route connection was lost, do not execute old path commands.
            route_ready = shared.route_manager is None or shared.route_manager.can_resume()
            if command is None or not enabled or not route_ready:
                safe_brake(actor, carla)
            else:
                actor.apply_control(carla.VehicleControl(
                    throttle=command.throttle, steer=command.steer, brake=command.brake))
            if stop.is_set():
                break
            if cfg.realtime_limit and not pace_tick(start_wall, tick_count + 1, cfg.dt, stop):
                break
            frame = world.tick(seconds=cfg.carla_timeout)
            tick_count += 1
            snapshot = world.get_snapshot()
            if snapshot.frame != frame:
                raise RuntimeError('CARLA frame mismatch')
            steps += 1
    finally:
        shared.finish()
        if actor is not None and actor.is_alive:
            try:
                safe_brake(actor, carla)
                if changed:
                    world.tick(seconds=cfg.carla_timeout)
            except Exception as exc:
                print(f'Final brake failed: {exc}', flush=True)
        if changed:
            try:
                world.apply_settings(previous)
            except Exception as exc:
                print(f'Could not restore settings: {exc}', flush=True)
        if owned and actor is not None:
            try:
                actor.destroy()
            except Exception as exc:
                print(f'Could not destroy actor: {exc}', flush=True)
        if rx is not None:
            rx.close()
        if tx is not None:
            tx.close()
