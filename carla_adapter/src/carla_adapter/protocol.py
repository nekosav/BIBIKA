"""Fixed-size little-endian float64 UDP messages for Simulink.

State:   [frame, sim_time, x, y, yaw_rad, vx, vy, speed, yaw_rate_rad_s] (9 doubles)
Command: [frame, throttle, steer, brake]                  (4 doubles)
Frame is an integer exactly representable as float64.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

STATE = struct.Struct('<9d')
COMMAND = struct.Struct('<4d')


@dataclass(frozen=True)
class Control:
    throttle: float
    steer: float
    brake: float


def encode_state(frame: int, sim_time: float, x: float, y: float,
                 yaw: float, vx: float, vy: float, speed: float, yaw_rate: float) -> bytes:
    if frame < 0 or frame > 2**53:
        raise ValueError('Invalid frame')
    return STATE.pack(frame, sim_time, x, y, yaw, vx, vy, speed, yaw_rate)


def decode_state(packet: bytes) -> tuple[float, ...]:
    if len(packet) != STATE.size:
        raise ValueError(f'State packet must be {STATE.size} bytes')
    return STATE.unpack(packet)


def encode_command(frame: int, control: Control) -> bytes:
    if frame < 0 or frame > 2**53:
        raise ValueError('Invalid frame')
    return COMMAND.pack(frame, control.throttle, control.steer, control.brake)


def decode_command(packet: bytes, expected_frame: int) -> Control | None:
    if len(packet) != COMMAND.size:
        return None
    frame, throttle, steer, brake = COMMAND.unpack(packet)
    if not (math.isfinite(frame) and frame == expected_frame):
        return None
    if not all(map(math.isfinite, (throttle, steer, brake))):
        return None
    if not (0 <= throttle <= 1 and -1 <= steer <= 1 and 0 <= brake <= 1):
        return None
    return Control(throttle, steer, brake)
