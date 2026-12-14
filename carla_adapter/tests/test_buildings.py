import json
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock, call

import carla

from carla_adapter.config import load_config
from carla_adapter.engine import Shared, run_loop


def test_adapter_restart_can_reenable_map_obstacles(monkeypatch, tmp_path):
    world = Mock(spec=carla.World)
    world.get_settings.side_effect = lambda: SimpleNamespace(synchronous_mode=False)
    world.get_actor.return_value.type_id = 'vehicle.tesla.model3'
    labels = carla.CityObjectLabel
    objects_by_label = {
        labels.Buildings: [1, 2],
        labels.Walls: [3],
        labels.Fences: [4],
        labels.GuardRail: [5],
        labels.Vegetation: [6],
        labels.Poles: [7],
        labels.TrafficSigns: [8],
        labels.TrafficLight: [9],
        labels.Static: [10],
        labels.Dynamic: [],
    }
    world.get_environment_objects.side_effect = lambda label: [
        SimpleNamespace(id=object_id) for object_id in objects_by_label[label]
    ]
    client = Mock(return_value=SimpleNamespace(get_world=lambda: world, set_timeout=Mock()))
    monkeypatch.setattr(carla, 'Client', client)
    monkeypatch.setattr('carla_adapter.engine.make_map_cache', lambda *_: ({}, ''))
    config_path = tmp_path / 'config.json'

    for no_buildings in (True, False):
        config_path.write_text(json.dumps({
            'no_buildings': no_buildings,
            'controller_mode': 'disabled',
            'actor_id': 3,
            'realtime_limit': False,
        }))
        stop = Event()

        def finish_after_tick(**_):
            stop.set()
            return 1

        world.tick.side_effect = finish_after_tick
        world.get_snapshot.return_value.frame = 1
        run_loop(load_config(config_path), Shared(), stop)

    assert world.get_environment_objects.call_args_list == [call(label) for label in objects_by_label] * 2
    obstacle_ids = set(range(1, 11))
    assert world.enable_environment_objects.call_args_list == [call(obstacle_ids, False), call(obstacle_ids, True)]
