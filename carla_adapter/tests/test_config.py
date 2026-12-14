import json
import pytest
from carla_adapter.config import load_config
from carla_adapter.protocol import Control, encode_command, decode_command

def test_default_config(tmp_path):
    p = tmp_path / 'config.json'
    p.write_text('{}')
    c = load_config(p)
    assert c.controller_mode == 'optional'
    assert c.dt == 0.05
    assert c.route_resolution is None
    assert c.lateral_offset == c.longitudinal_offset == c.heading_offset == 0.0

def test_invalid_config(tmp_path):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({'dt': 0.2}))
    with pytest.raises(ValueError):
        load_config(p)

def test_route_resolution_is_independent_of_topology_resolution(tmp_path):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({'topology_resolution': 0.5, 'route_resolution': 2}))
    c = load_config(p)
    assert c.topology_resolution == 0.5
    assert c.route_resolution == 2

@pytest.mark.parametrize('resolution', [0.5, 1, True, None, '2', float('inf'), float('nan')])
def test_route_resolution_must_exceed_topology_resolution(tmp_path, resolution):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({'route_resolution': resolution}))
    with pytest.raises(ValueError, match='route_resolution'):
        load_config(p)

def test_teleport_offsets_accept_signed_numbers(tmp_path):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({'lateral_offset': -1.5, 'longitudinal_offset': 2, 'heading_offset': -15}))
    c = load_config(p)
    assert c.lateral_offset == -1.5
    assert c.longitudinal_offset == 2
    assert c.heading_offset == -15

@pytest.mark.parametrize('name', ['lateral_offset', 'longitudinal_offset', 'heading_offset'])
@pytest.mark.parametrize('value', [True, None, '2', float('inf'), float('nan')])
def test_teleport_offsets_must_be_finite_numbers(tmp_path, name, value):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({name: value}))
    with pytest.raises(ValueError, match=name):
        load_config(p)

def test_protocol_compatibility():
    packet = encode_command(17, Control(0.5, 0.1, 0.0))
    assert decode_command(packet, 17) == Control(0.5, 0.1, 0.0)
    assert decode_command(packet, 18) is None
