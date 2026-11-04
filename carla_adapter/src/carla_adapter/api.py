"""Read-only HTTP endpoints backed by snapshots from the simulation thread."""
from fastapi import FastAPI, HTTPException
from fastapi.responses import PlainTextResponse
from .engine import Shared


def build_app(shared: Shared):
    app = FastAPI(title='BIBIKA CARLA Adapter', version='0.3.0')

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

    return app
