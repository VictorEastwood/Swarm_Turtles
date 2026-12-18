import importlib.util
import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('configure_can', ROOT / 'scripts/configure_can.py')
can = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(can)


def params(name='motors.example.yaml'):
    return yaml.safe_load((ROOT / 'config' / name).read_text())['/**']['ros__parameters']


def test_default_and_legacy():
    default = can.load_channels(params('motors.yaml'))
    assert default == can.load_channels({'can_interface': 'can0'})
    assert default[0].commands()[1][-4:] == ['fd', 'off', 'restart-ms', '100']
    assert can.load_channels(params('motors.yaml'), 'other')[0].name == 'other'


def test_mixed():
    config = params()
    classic, fd = can.load_channels(config)
    assert classic.mode == 'CAN'
    assert fd.tx_frame == 'CANFD' and fd.brs
    assert fd.commands()[1][-6:] == ['dbitrate', '5000000', 'fd', 'on', 'restart-ms', '100']
    config['can_config.can1.mode'] = 'CAN'
    assert not can.load_channels(config)[1].brs
    with pytest.raises(ValueError):
        can.load_channels(config, 'can2')


@pytest.mark.parametrize('key,value', [
    ('motor_config.right_motor.can_id', 1),
    ('motor_config.left_motor.channel', 'can2'),
    ('can_interfaces', ['can0', 'can0']),
    ('can_config.can0.tx_frame', 'CANFD'),
    ('can_config.can1.dbitrate', 0),
    ('can_config.can1.mode', 'invalid'),
    ('can_interface', 'can0'),
])
def test_reject(key, value):
    config = params()
    config[key] = value
    with pytest.raises(ValueError):
        can.load_channels(config)


def test_readback(monkeypatch):
    channel = can.load_channels(params())[1]
    data = {'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000},
            'data_bittiming': {'bitrate': 5000000}}
    link = {'flags': ['UP'], 'mtu': 72, 'linkinfo': {'info_kind': 'can', 'info_data': data}}
    monkeypatch.setattr(can, 'run', lambda command: json.dumps([link]))
    assert can.inspect(channel, True) == 'can'
    data['data_bittiming']['bitrate'] = 2000000
    with pytest.raises(ValueError, match='dbitrate'):
        can.inspect(channel, True)
    link['linkinfo']['info_kind'] = 'ether'
    with pytest.raises(ValueError, match='non-CAN'):
        can.inspect(channel, False)


def test_two_channel_preflight(monkeypatch):
    commands = []

    def simulate(command):
        commands.append(command)
        if command[-1] == 'can1':
            raise RuntimeError('no such device')
        return json.dumps([{'linkinfo': {'info_kind': 'can'}}])

    monkeypatch.setattr(can, 'run', simulate)
    monkeypatch.setattr(can.sys, 'argv', [
        'configure_can', '--config', str(ROOT / 'config' / 'motors.example.yaml')])
    assert can.main() == 1
    assert len(commands) == 2
    assert all('set' not in command for command in commands)


def test_invalid_same_bus_master():
    config = params()
    config['motor_config.right_motor.master_id'] = 17
    assert len(can.load_channels(config)) == 2
    config['motor_config.right_motor.channel'] = 'can0'
    with pytest.raises(ValueError, match='master_id'):
        can.load_channels(config)
