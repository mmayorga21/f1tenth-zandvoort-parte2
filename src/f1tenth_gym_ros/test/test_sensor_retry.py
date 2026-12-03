"""A lost synchronized frame is retried without advancing the simulation."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time

from f1tenth_gym_ros.gym_bridge import GymBridge


class FramePublished(Exception):
    pass


def bridge(state='running', commands_ready=False, elapsed=.05):
    publisher = Mock()
    publisher.publish.side_effect = FramePublished
    return SimpleNamespace(
        synchronize_commands=True, last_sensor_time_ns=10_000_000,
        last_ready_sensor_time=0., now=lambda: elapsed,
        session=SimpleNamespace(time_ns=10_000_000, state=state),
        gate=SimpleNamespace(released=False, commands_ready=Mock(return_value=commands_ready)),
        sim_stamp=lambda: Time(nanosec=10_000_000), names=['ego'], states={'ego': {}},
        angle_min=-1., angle_max=1., angle_inc=.1,
        obs={'scans': [[1., 2.]]}, scan_pubs={'ego': publisher}, env=Mock())


def test_missing_command_republishes_identical_sensor_frame_without_physics():
    node = bridge()
    with pytest.raises(FramePublished):
        GymBridge.timer_callback(node)
    scan = node.scan_pubs['ego'].publish.call_args.args[0]
    assert scan.header.stamp.nanosec == node.session.time_ns
    assert list(scan.ranges) == node.obs['scans'][0]
    node.env.step.assert_not_called()
    assert node.last_ready_sensor_time == .05


@pytest.mark.parametrize('state,ready,elapsed', [
    ('running', True, .05), ('running', False, .049), ('ended', False, .05)])
def test_no_retry_after_acknowledgement_before_interval_or_after_stop(state, ready, elapsed):
    node = bridge(state, ready, elapsed)
    GymBridge.timer_callback(node)
    node.scan_pubs['ego'].publish.assert_not_called()
    node.env.step.assert_not_called()


def test_legacy_unsynchronized_mode_does_not_replay_frames():
    node = bridge()
    node.synchronize_commands = False
    GymBridge.timer_callback(node)
    node.scan_pubs['ego'].publish.assert_not_called()
