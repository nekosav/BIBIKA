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

def test_invalid_config(tmp_path):
    p = tmp_path / 'config.json'
    p.write_text(json.dumps({'dt': 0.2}))
    with pytest.raises(ValueError):
        load_config(p)

def test_protocol_compatibility():
    packet = encode_command(17, Control(0.5, 0.1, 0.0))
    assert decode_command(packet, 17) == Control(0.5, 0.1, 0.0)
    assert decode_command(packet, 18) is None
