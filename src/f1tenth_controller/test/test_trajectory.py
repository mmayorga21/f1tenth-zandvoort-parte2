"""Distance limits, fading and resets for visual trajectory histories."""
import math

import pytest

from f1tenth_controller.trajectory import Trajectory


def test_tail_is_exactly_half_a_388_metre_track_after_a_long_drive():
    trail = Trajectory(194.0)
    for x in range(401):
        trail.add(float(x), 0.0)
    points = [point for _, _, line in trail.bands() for point in line]
    assert min(x for x, _ in points) == pytest.approx(206.0)
    assert max(x for x, _ in points) == pytest.approx(400.0)


def test_tail_interpolates_between_samples_instead_of_exceeding_the_limit():
    trail = Trajectory(2.5)
    for x in range(11):
        trail.add(float(x), 0.0)
    points = [point for _, _, line in trail.bands() for point in line]
    assert min(x for x, _ in points) == pytest.approx(7.5)
    assert max(x for x, _ in points) == pytest.approx(10.0)


def test_oldest_bands_fade_and_a_short_new_trail_stays_opaque():
    trail = Trajectory(20.0)
    trail.add(0.0, 0.0)
    trail.add(1.0, 0.0)
    assert all(alpha == .9 for _, alpha, _ in trail.bands())
    for x in range(2, 41):
        trail.add(float(x), 0.0)
    alpha = [a for _, a, _ in trail.bands()]
    assert alpha == sorted(alpha, reverse=True)
    assert alpha[0] == .9 and 0.0 < alpha[-1] < .2


def test_stopped_vehicle_does_not_add_distance_or_grow_memory():
    trail = Trajectory(20.0)
    trail.add(0.0, 0.0)
    trail.add(5.0, 0.0)
    before = trail.bands()
    for _ in range(1000):
        trail.add(5.0, 0.0)
    assert trail.distance == 5.0
    assert trail.bands() == before


def test_reset_does_not_connect_the_previous_attempt_to_the_new_start():
    trail = Trajectory(20.0)
    trail.add(0.0, 0.0)
    trail.add(100.0, 0.0)
    trail.clear()
    trail.add(-100.0, 0.0)
    assert trail.distance == 0.0
    assert trail.bands() == []


def test_dense_odometry_has_bounded_storage_and_invalid_points_are_ignored():
    trail = Trajectory(3.0)
    for step in range(10001):
        trail.add(step*.001, 0.0)
    assert len(trail.points) <= math.ceil(3.0/.15)+2
    before = trail.distance
    trail.add(math.nan, 0.0)
    assert trail.distance == before
