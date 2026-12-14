"""JSON configuration with explicit validation and relative path support."""
from dataclasses import dataclass
import json
from pathlib import Path
from sys import float_info

@dataclass(frozen=True)
class Config:
    carla_host: str = '127.0.0.1'
    carla_port: int = 2000
    carla_timeout: float = 15.0
    dt: float = 0.05
    realtime_limit: bool = True  # Never advance sim faster than wall time
    actor_id: int | None = None
    blueprint: str = 'vehicle.tesla.model3'
    controller_mode: str = 'optional'  # optional | required | disabled
    state_host: str = '127.0.0.1'
    state_port: int = 25000
    control_bind_host: str = '127.0.0.1'
    control_port: int = 25001
    controller_timeout: float = 5.0
    disconnected_wait: float = 0.05
    route_host: str = '127.0.0.1'
    route_port: int = 25002
    route_max_points: int = 1000
    route_ack_timeout: float = 3.0
    api_host: str = '127.0.0.1'
    api_port: int = 8080
    max_steps: int = 0
    topology_resolution: float = 1.0  # metres between centerline waypoints
    route_resolution: float | None = None  # target metres between Dispatch route points
    no_buildings: bool = False
    lateral_offset: float = 0.0  # metres to the right of the teleport heading
    longitudinal_offset: float = 0.0  # metres forward along the teleport heading
    heading_offset: float = 0.0  # degrees added to the teleport heading


def load_config(filename: str | Path) -> Config:
    with Path(filename).open(encoding='utf-8') as f:
        raw = json.load(f)
    if not isinstance(raw, dict):
        raise ValueError('Config must be a JSON object')
    known = set(Config.__dataclass_fields__)
    if set(raw) - known:
        raise ValueError(f'Unknown config keys: {sorted(set(raw)-known)}')
    cfg = Config(**raw)
    if cfg.controller_mode not in ('optional', 'required', 'disabled'):
        raise ValueError('controller_mode must be optional, required, or disabled')
    if not isinstance(cfg.realtime_limit, bool):
        raise ValueError('realtime_limit must be boolean')
    if not (0.001 <= cfg.dt <= 0.1):
        raise ValueError('dt must be in [0.001, 0.1] for current physics substep settings')
    if not isinstance(cfg.topology_resolution, (int, float)) or isinstance(cfg.topology_resolution, bool) or not (0.2 <= cfg.topology_resolution <= 10.0):
        raise ValueError('topology_resolution must be in [0.2, 10.0] metres')
    if 'route_resolution' in raw:
        resolution = cfg.route_resolution
        if (not isinstance(resolution, (int, float)) or isinstance(resolution, bool)
                or not cfg.topology_resolution < resolution <= float_info.max):
            raise ValueError('route_resolution must be finite and greater than topology_resolution')
    if cfg.controller_timeout <= 0 or cfg.disconnected_wait < 0:
        raise ValueError('Timeouts must be nonnegative (controller_timeout positive)')
    for port in (cfg.carla_port, cfg.state_port, cfg.control_port, cfg.route_port, cfg.api_port):
        if not isinstance(port, int) or isinstance(port, bool) or not 1 <= port <= 65535:
            raise ValueError('Invalid TCP/UDP port')
    if not isinstance(cfg.max_steps, int) or cfg.max_steps < 0:
        raise ValueError('max_steps must be nonnegative integer')
    if not isinstance(cfg.route_max_points, int) or isinstance(cfg.route_max_points, bool) or cfg.route_max_points < 2 or cfg.route_max_points > 100000:
        raise ValueError('Invalid route_max_points')
    if cfg.route_ack_timeout <= 0:
        raise ValueError('route_ack_timeout must be positive')
    if not isinstance(cfg.no_buildings, bool):
        raise ValueError('no_buildings must be boolean')
    for name, unit in (('lateral_offset', 'metres'), ('longitudinal_offset', 'metres'),
                       ('heading_offset', 'degrees')):
        value = getattr(cfg, name)
        if (not isinstance(value, (int, float)) or isinstance(value, bool)
                or not -float_info.max <= value <= float_info.max):
            raise ValueError(f'{name} must be a finite number in {unit}')
    return cfg
