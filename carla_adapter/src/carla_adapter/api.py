"""Read-only HTTP endpoints backed by snapshots from the simulation thread."""
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict, field_validator
import math
from .control_requests import RequestError
from fastapi.responses import PlainTextResponse
from .engine import Shared
from .route_manager import RouteError


class Position(BaseModel):
    model_config = ConfigDict(extra='forbid')
    x: float
    y: float
    z: float

    @field_validator('x', 'y', 'z')
    @classmethod
    def finite(cls, value: float):
        if not math.isfinite(value):
            raise ValueError('Coordinate must be finite')
        return value


class Rotation(BaseModel):
    model_config = ConfigDict(extra='forbid')
    pitch: float
    yaw: float
    roll: float

    @field_validator('pitch', 'yaw', 'roll')
    @classmethod
    def finite(cls, value: float):
        if not math.isfinite(value):
            raise ValueError('Angle must be finite')
        return value


class TeleportRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    position: Position
    rotation: Rotation
    reset_physics: bool = True


class RoutePoint(BaseModel):
    model_config = ConfigDict(extra='forbid')
    x: float
    y: float

    @field_validator('x', 'y')
    @classmethod
    def finite(cls, value: float):
        if not math.isfinite(value):
            raise ValueError('Route coordinate must be finite')
        return value


class RouteRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    route_id: int
    points: list[RoutePoint]

    @field_validator('route_id')
    @classmethod
    def valid_route_id(cls, value: int):
        if not 0 <= value <= 0xFFFFFFFF:
            raise ValueError('route_id must be uint32')
        return value


class EmptyRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')


def build_app(shared: Shared):
    app = FastAPI(title='BIBIKA CARLA Adapter', version='0.9.0')

    @app.get('/health')
    def health():
        with shared.lock:
            return dict(shared.status)

    @app.get('/vehicle/state')
    def state():
        with shared.lock:
            if shared.state is None:
                raise HTTPException(status_code=503, detail='Vehicle state not available yet')
            return dict(shared.state)

    @app.get('/map/topology')
    def topology():
        with shared.lock:
            value = shared.topology
        if value is None:
            raise HTTPException(status_code=503, detail='Map not ready')
        return value

    @app.get('/map/opendrive', response_class=PlainTextResponse)
    def opendrive():
        with shared.lock:
            value = shared.opendrive
        if value is None:
            raise HTTPException(status_code=503, detail='Map not ready')
        return value

    def send_control_operation(operation: str, payload: dict | None = None):
        try:
            return shared.mailbox.submit(operation, payload, timeout=20.0)
        except RequestError as exc:
            raise HTTPException(status_code=exc.status_code, detail=exc.detail)

    @app.post('/vehicle/stop')
    def stop_vehicle(request: EmptyRequest):
        return send_control_operation('stop')

    @app.post('/vehicle/resume')
    def resume_vehicle(request: EmptyRequest):
        return send_control_operation('resume')

    @app.post('/vehicle/teleport')
    def teleport_vehicle(request: TeleportRequest):
        return send_control_operation('teleport', request.model_dump())

    @app.post('/vehicle/route', status_code=202)
    def submit_route(request: RouteRequest):
        with shared.lock:
            if shared.control_enabled:
                raise HTTPException(status_code=409, detail='Call /vehicle/stop before uploading route')
        if shared.route_manager is None:
            raise HTTPException(status_code=503, detail='Route manager is not ready')
        points = tuple((p.x, p.y) for p in request.points)
        try:
            return shared.route_manager.submit(request.route_id, points)
        except RouteError as exc:
            raise HTTPException(status_code=exc.code, detail=exc.detail)

    @app.get('/vehicle/route/status')
    def route_status():
        if shared.route_manager is None:
            raise HTTPException(status_code=503, detail='Route manager is not ready')
        return shared.route_manager.status()

    return app
