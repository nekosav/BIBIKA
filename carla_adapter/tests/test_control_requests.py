import threading
import time
from types import SimpleNamespace

import pytest
from carla_adapter.control_requests import ControlMailbox, RequestError, apply_teleport


class FakeVehicle:
    def __init__(self):
        self.calls = []
        self.transform = None

    def apply_control(self, v):
        self.calls.append(('control', v))

    def set_target_velocity(self, v):
        self.calls.append(('linear', v))

    def set_target_angular_velocity(self, v):
        self.calls.append(('angular', v))

    def set_transform(self, v):
        self.calls.append(('transform', v))
        self.transform = v

    def get_transform(self):
        return self.transform


class FakeCarla:
    @staticmethod
    def VehicleControl(**kw):
        return SimpleNamespace(**kw)

    @staticmethod
    def Vector3D(x, y, z):
        return (x, y, z)

    @staticmethod
    def Location(**kw):
        return SimpleNamespace(**kw)

    @staticmethod
    def Rotation(**kw):
        return SimpleNamespace(**kw)

    @staticmethod
    def Transform(loc, rot):
        return SimpleNamespace(location=loc, rotation=rot)


def test_teleport_brakes_and_zeros_velocities():
    actor = FakeVehicle()
    out = apply_teleport(actor, FakeCarla,
                         {'x': 10, 'y': 20, 'z': 0.5},
                         {'pitch': 0, 'yaw': 35, 'roll': 0}, True)
    assert out['success']
    assert out['state']['rotation']['yaw'] == 35
    assert [name for name, _ in actor.calls] == [
        'control', 'linear', 'angular', 'transform', 'linear', 'angular'
    ]
    assert actor.calls[0][1].brake == 1


def test_mailbox_waits_for_simulation_thread():
    box = ControlMailbox()
    box.ready.set()
    result = []
    thread = threading.Thread(target=lambda: result.append(box.submit('stop', timeout=1)))
    thread.start()
    for _ in range(100):
        if not box.queue.empty():
            break
        time.sleep(0.001)
    box.drain(lambda op, payload: {'success': True, 'stopped': op == 'stop'})
    thread.join(1)
    assert result == [{'success': True, 'stopped': True}]


def test_mailbox_rejects_not_ready():
    with pytest.raises(RequestError) as exc:
        ControlMailbox().submit('stop')
    assert exc.value.status_code == 503


def test_mailbox_expired_request_not_executed():
    box = ControlMailbox()
    box.ready.set()
    with pytest.raises(RequestError) as exc:
        box.submit('teleport', timeout=0.001)
    assert exc.value.status_code == 504
    called = []
    box.drain(lambda *args: called.append(args))
    assert called == []


def test_api_rejects_nonfinite_values():
    from pydantic import ValidationError
    from carla_adapter.api import TeleportRequest
    with pytest.raises(ValidationError):
        TeleportRequest.model_validate({
            'position': {'x': float('nan'), 'y': 0, 'z': 1},
            'rotation': {'pitch': 0, 'yaw': 0, 'roll': 0},
        })
