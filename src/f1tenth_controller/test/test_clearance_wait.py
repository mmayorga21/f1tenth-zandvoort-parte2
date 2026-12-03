"""A blocked but healthy scan can brake without disabling the controller."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from f1tenth_controller.gap import FollowGap, Decision
from f1tenth_controller.gap_node import GapFollower


def controller(enabled):
    return SimpleNamespace(
        wait_for_clearance=enabled, synchronize_commands=False, max_scan_age=.15,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        gate=SimpleNamespace(armed=True, status={}, health=lambda *args: None),
        count_publishers=lambda topic: 1, drive=SimpleNamespace(topic_name='/drive'),
        previous_stamp=None, core=FollowGap(), speed_scale=.5,
        last_decision=Decision(speed=1.0, steering=.12, target_angle=.2),
        publish_command=Mock(), stop=Mock())


def scan(distance, stamp=0):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=stamp)),
        ranges=np.full(1080, distance), angle_min=-2.35, angle_increment=4.7/1080,
        range_min=0.0, range_max=30.0)


@pytest.mark.parametrize('distance', [.6, .3])
def test_blocked_passage_brakes_with_last_steering_and_keeps_observing(distance):
    node = controller(True)
    GapFollower.on_scan(node, scan(distance))
    node.stop.assert_not_called()
    node.publish_command.assert_called_once_with(0.0, .12)
    assert node.gate.armed
    assert node.last_decision.reason == 'waiting_for_clearance'
    assert node.core.previous_steering == .12
    assert node.core.previous_target == .2
    assert node.core.previous_speed == 0.0
    GapFollower.on_scan(node, scan(6.0, 10_000_000))
    assert node.last_decision.reason == 'following_gap'
    assert node.publish_command.call_args.args[0] > 0.0
    node.stop.assert_not_called()


def test_default_policy_still_disarms_on_a_blocked_passage():
    node = controller(False)
    GapFollower.on_scan(node, scan(.6))
    node.stop.assert_called_once_with('no_safe_gap')


@pytest.mark.parametrize('distance', [np.nan, 0.0, -np.inf])
def test_invalid_front_data_still_disarms_when_waiting_is_enabled(distance):
    node = controller(True)
    GapFollower.on_scan(node, scan(distance))
    node.stop.assert_called_once_with('front_obstacle_or_invalid_data')


def test_synchronized_duplicate_retries_exact_command_without_recomputing():
    node = controller(True)
    node.synchronize_commands = True
    node.previous_stamp = 1_000_000_000
    node.core.decide = Mock(side_effect=AssertionError('Duplicate must not advance the controller'))
    GapFollower.on_scan(node, scan(6.0))
    node.publish_command.assert_called_once_with(1.0, .12)
    node.core.decide.assert_not_called()
    node.stop.assert_not_called()


def test_synchronized_older_scan_cannot_retry_a_command_for_a_newer_frame():
    node = controller(True)
    node.synchronize_commands = True
    node.previous_stamp = 1_010_000_000
    GapFollower.on_scan(node, scan(6.0))
    node.publish_command.assert_not_called()
    node.stop.assert_not_called()
