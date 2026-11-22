import threading
from carla_adapter.config import load_config
from carla_adapter.engine import pace_tick


def test_pacing_returns_without_wait_when_late():
    import time
    assert pace_tick(time.monotonic() - 10, 1, 0.05, threading.Event())


def test_pacing_interruptible():
    import time
    stop = threading.Event()
    stop.set()
    assert not pace_tick(time.monotonic(), 10, 0.05, stop)


def test_realtime_config(tmp_path):
    p = tmp_path / "config.json"
    p.write_text('{"realtime_limit": false}')
    assert load_config(p).realtime_limit is False
    p.write_text('{"realtime_limit": "false"}')
    import pytest
    with pytest.raises(ValueError):
        load_config(p)
