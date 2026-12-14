"""Thread-safe requests to the CARLA tick owner (never touch actors from HTTP threads)."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from queue import Empty, Queue
from threading import Event, Lock
from typing import Any


class RequestError(Exception):
    def __init__(self, status_code: int, detail: str):
        super().__init__(detail)
        self.status_code = status_code
        self.detail = detail


@dataclass
class Request:
    operation: str
    payload: dict[str, Any] = field(default_factory=dict)
    done: Event = field(default_factory=Event)
    result: dict | None = None
    error: RequestError | None = None
    cancelled: bool = False
    started: bool = False
    lock: Lock = field(default_factory=Lock)


class ControlMailbox:
    def __init__(self):
        self.queue: Queue[Request] = Queue()
        self.ready = Event()
        self.closed = Event()

    def submit(self, operation: str, payload: dict | None = None, timeout: float = 10.0) -> dict:
        if self.closed.is_set() or not self.ready.is_set():
            raise RequestError(503, 'Simulation engine is not ready')
        req = Request(operation, payload or {})
        self.queue.put(req)
        if not req.done.wait(timeout):
            # Only requests not yet started may be cancelled. An active request
            # has no safe synchronous rollback; report its uncertain outcome.
            with req.lock:
                if not req.done.is_set():
                    req.cancelled = True
            raise RequestError(504, 'Timed out waiting for simulation loop')
        if req.error is not None:
            raise req.error
        assert req.result is not None
        return req.result

    def drain(self, handler):
        while True:
            try:
                req = self.queue.get_nowait()
            except Empty:
                break
            with req.lock:
                if req.cancelled:
                    req.done.set()
                    continue
                req.started = True
            try:
                req.result = handler(req.operation, req.payload)
            except RequestError as exc:
                req.error = exc
            except Exception as exc:
                req.error = RequestError(500, f'CARLA operation failed: {exc}')
            finally:
                req.done.set()

    def close(self):
        self.closed.set()
        self.ready.clear()
        while True:
            try:
                req = self.queue.get_nowait()
            except Empty:
                break
            req.error = RequestError(503, 'Simulation engine stopped')
            req.done.set()


def apply_teleport(
    actor, carla, position: dict, rotation: dict, reset_physics: bool, *,
    lateral_offset: float = 0.0, longitudinal_offset: float = 0.0, heading_offset: float = 0.0,
):
    """Called only on the simulation thread, with control already locked out."""
    target_yaw = rotation['yaw']
    yaw = math.radians(target_yaw)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    location = carla.Location(
        x=position['x'] + (longitudinal_offset * cos_yaw - lateral_offset * sin_yaw),
        y=position['y'] + (longitudinal_offset * sin_yaw + lateral_offset * cos_yaw),
        z=position['z'],
    )
    if not (math.isfinite(location.x) and math.isfinite(location.y)):
        raise RequestError(422, 'Teleport destination is outside the CARLA coordinate range')
    if heading_offset:
        requested_yaw = math.remainder(target_yaw, 360.0)
        wrapped_offset = math.remainder(heading_offset, 360.0)
        target_yaw = math.remainder(requested_yaw + wrapped_offset, 360.0)
    target = carla.Transform(
        location,
        carla.Rotation(pitch=rotation['pitch'], yaw=target_yaw, roll=rotation['roll']),
    )
    safe = carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0)
    zero = carla.Vector3D(0.0, 0.0, 0.0)
    actor.apply_control(safe)
    actor.set_target_velocity(zero)
    actor.set_target_angular_velocity(zero)
    actor.set_transform(target)
    if reset_physics:
        actor.set_target_velocity(zero)
        actor.set_target_angular_velocity(zero)
    actual = actor.get_transform()
    return {
        'success': True,
        'state': {
            'position': {'x': actual.location.x, 'y': actual.location.y, 'z': actual.location.z},
            'rotation': {'pitch': actual.rotation.pitch, 'yaw': actual.rotation.yaw, 'roll': actual.rotation.roll},
        },
    }
