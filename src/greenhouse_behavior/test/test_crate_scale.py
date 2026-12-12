"""Unit tests for the crate scale (force/torque -> load weight)."""

import pytest
from greenhouse_behavior.crate_scale import GRAVITY, CrateScale


def force_for(load_kg, crate_kg=0.5):
    return -(load_kg + crate_kg) * GRAVITY


def test_no_reading_yet():
    scale = CrateScale()
    assert scale.weight() is None
    assert scale.apple_count() == 0
    assert not scale.is_full()


def test_empty_crate_weighs_nothing():
    scale = CrateScale()
    scale.add_force(0.0, -4.9)  # measured in the simulation for the empty crate
    assert scale.weight() == pytest.approx(0.0)


@pytest.mark.parametrize("apples", [1, 2, 3, 4, 5])
def test_apples_are_counted(apples):
    scale = CrateScale()
    scale.add_force(0.0, force_for(apples * 0.15))
    assert scale.apple_count() == apples


def test_full_at_five_apples_not_at_four():
    scale = CrateScale()
    scale.add_force(0.0, force_for(4 * 0.15))
    assert not scale.is_full()
    scale.add_force(10.0, force_for(5 * 0.15))  # the old reading has left the window
    assert scale.is_full()


def test_driving_spikes_are_filtered():
    """Values from the simulation: three apples, -9.31 N at rest, -7.8..-11.2 N while driving."""
    scale = CrateScale()
    readings = [-9.31] * 10 + [-11.23, -7.84, -10.9, -8.1] + [-9.31] * 10
    for i, f in enumerate(readings):
        scale.add_force(i / 30, f)
    assert scale.apple_count() == 3
    assert scale.weight() == pytest.approx(0.45, abs=0.01)


def test_old_readings_leave_the_window():
    scale = CrateScale(window_s=1.0)
    for i in range(30):
        scale.add_force(i / 30, force_for(0.0))
    for i in range(30, 90):
        scale.add_force(i / 30, force_for(0.3))
    assert scale.apple_count() == 2


def test_negative_load_is_clamped():
    scale = CrateScale()
    scale.add_force(0.0, -3.0)  # less than the crate itself, e.g. bouncing over a bump
    assert scale.weight() == 0.0


def test_time_going_back_resets_the_window():
    scale = CrateScale()
    scale.add_force(100.0, force_for(0.75))
    scale.add_force(1.0, force_for(0.0))  # world reset
    assert scale.weight() == pytest.approx(0.0)
