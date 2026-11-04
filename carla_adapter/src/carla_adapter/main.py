import argparse
import threading
import uvicorn
from .config import load_config
from .engine import Shared, run_loop
from .api import build_app


def main():
    parser = argparse.ArgumentParser(description='Single-process CARLA simulation and read-only API')
    parser.add_argument('--config', default='config.json')
    args = parser.parse_args()
    cfg = load_config(args.config)
    shared = Shared()
    stop = threading.Event()
    errors = []

    def worker():
        try:
            run_loop(cfg, shared, stop)
        except Exception as exc:
            errors.append(exc)
            print(f'Simulation engine failed: {exc}', flush=True)
        finally:
            shared.finish()

    thread = threading.Thread(target=worker, name='carla-simulation', daemon=False)
    thread.start()
    try:
        uvicorn.run(build_app(shared), host=cfg.api_host, port=cfg.api_port, workers=1)
    finally:
        stop.set()
        thread.join(timeout=cfg.controller_timeout + cfg.carla_timeout + 5)
        if thread.is_alive():
            print('WARNING: simulation thread has not stopped cleanly', flush=True)
    if errors:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
