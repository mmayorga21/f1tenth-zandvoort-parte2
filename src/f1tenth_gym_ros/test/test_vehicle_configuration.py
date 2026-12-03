"""Bindings and geometry must agree between launch and physics."""
import math

import pytest

from f1tenth_gym_ros.vehicle_configuration import formation_parameters, vehicle_specs
from f1tenth_gym_ros.dual_control import MultiControlGate


def formation():
    return {'formation': {'reference_pose': [0.0, 0.0, 1.1954730407943466]},
            'vehicles': [{'id': name, 'start_offset_m': {'forward': forward, 'left': left}}
                         for name, forward, left in [('ego', 0.0, 0.5), ('opp', 5.0, 0.5),
                                                    ('opp2', 0.0, -0.5), ('opp3', 5.0, -0.5)]],
            'session': {'target_laps_per_vehicle': 10}}


def test_rectangle_uses_track_heading_and_independent_topics():
    specs = vehicle_specs(formation_parameters(formation()))
    assert math.dist(specs[0].start[:2], specs[1].start[:2]) == pytest.approx(5.0)
    assert math.dist(specs[0].start[:2], specs[2].start[:2]) == pytest.approx(1.0)
    assert math.dist(specs[0].start[:2], specs[3].start[:2]) == pytest.approx(math.sqrt(26))
    assert len({topic for v in specs for topic in (v.scan_topic, v.odom_topic, v.drive_topic)}) == 12
    assert specs[3].scan_topic == '/opp3/scan'


@pytest.mark.parametrize('change', [
    {'num_agent': 5}, {'vehicle_ids': ['ego']*4}, {'vehicle_ids': ['ego', 'opp', 'opp2', 'bad/name']},
    {'vehicle_start_poses': [0.0]*11}, {'vehicle_start_poses': [math.nan]*12},
])
def test_invalid_bindings_fail_before_start(change):
    with pytest.raises(ValueError):
        vehicle_specs({**formation_parameters(formation()), **change})


@pytest.mark.parametrize('missing', ['ego', 'opp', 'opp2', 'opp3'])
def test_every_controller_is_required_and_command_loss_invalidates(missing):
    names = ('ego', 'opp', 'opp2', 'opp3')
    gate = MultiControlGate(names)
    gate.reset(('run', 'session'))
    for name in names:
        if name != missing:
            gate.on_drive(name, 0.0)
            gate.on_controller(name, {'identity': ['run', 'session'], 'armed': True}, 0.0)
    publishers = dict.fromkeys(names, 1)
    assert gate.health(0.0, publishers) == missing+'_drive_timeout'
    gate.on_drive(missing, 0.0)
    gate.on_controller(missing, {'identity': ['run', 'session'], 'armed': True}, 0.0)
    assert gate.health(0.0, publishers) is None
    for name in names:
        if name != missing:
            gate.on_drive(name, 0.29)
    assert gate.health(0.31, publishers) == missing+'_drive_timeout'


def test_physics_requires_all_commands_from_the_same_sensor_frame():
    gate = MultiControlGate(('ego', 'opp', 'opp2', 'opp3'))
    gate.reset(('run', 'session'))
    assert not gate.commands_ready(0)
    assert not gate.commands_ready(None)
    for v in gate.vehicles[:-1]:
        gate.on_drive(v, .1, 100_000_000)
    gate.on_drive('opp3', .1, 90_000_000)
    assert not gate.commands_ready(100_000_000)
    gate.on_drive('opp3', .1, 100_000_000)
    assert gate.commands_ready(100_000_000)
    assert not gate.commands_ready(110_000_000)
    gate.reset(('run', 'new_session'))
    assert not gate.commands_ready(100_000_000)
