"""Unit tests for the simulated harvest bookkeeping."""

import pytest
from greenhouse_behavior.harvest_model import HarvestModel, Station

STATIONS = [Station("row_a", 4.0, 0.3), Station("row_b", 6.2, 0.3)]


def make_model(apples_per_row=5, capacity=3.0):
    return HarvestModel(STATIONS, apples_per_row, apple_mass_kg=0.2, crate_capacity_kg=capacity)


def test_starts_empty():
    model = make_model()
    assert model.weight_kg == 0.0
    assert not model.full
    assert model.remaining == {"row_a": 5, "row_b": 5}


def test_nearest_station_within_radius():
    model = make_model()
    assert model.nearest_station(4.2, 0.4, 0.6).name == "row_a"
    assert model.nearest_station(6.0, 0.0, 0.6).name == "row_b"


def test_no_station_when_too_far():
    assert make_model().nearest_station(5.1, 0.3, 0.6) is None


def test_pick_moves_apple_into_crate():
    model = make_model()
    assert model.pick_one("row_a")
    assert model.remaining["row_a"] == 4
    assert model.weight_kg == pytest.approx(0.2)


def test_empty_row_cannot_be_picked():
    model = make_model(apples_per_row=1)
    assert model.pick_one("row_a")
    assert not model.pick_one("row_a")
    assert model.apples_in_crate == 1


def test_crate_capacity_stops_picking():
    model = make_model(apples_per_row=10, capacity=1.0)  # room for 5 apples
    picked = sum(model.pick_one("row_a") for _ in range(10))
    assert picked == 5
    assert model.full
    assert model.remaining["row_a"] == 5


def test_unload_empties_crate_and_counts_delivery():
    model = make_model()
    for _ in range(3):
        model.pick_one("row_a")
    assert model.unload() == 3
    assert model.weight_kg == 0.0
    assert model.delivered == 3
    assert not model.full


def test_needs_stations():
    with pytest.raises(ValueError):
        HarvestModel([], 5, 0.2, 3.0)
