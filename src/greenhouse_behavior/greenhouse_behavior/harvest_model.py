"""Simulated harvest: apple rows and the crate on the robot (plain Python, no ROS).

Kept free of ROS imports so the bookkeeping can be unit tested on its own;
harvest_node.py wraps it with services and topics.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Station:
    """Where the robot stands (map frame) to harvest one planter row."""

    name: str
    x: float
    y: float


class HarvestModel:
    def __init__(self, stations, apples_per_row, apple_mass_kg, crate_capacity_kg):
        if not stations:
            raise ValueError("at least one harvest station is needed")
        self.stations = list(stations)
        self.apple_mass_kg = apple_mass_kg
        self.crate_capacity_kg = crate_capacity_kg
        self.remaining = {s.name: apples_per_row for s in self.stations}
        self.apples_in_crate = 0
        self.delivered = 0

    @property
    def weight_kg(self):
        return self.apples_in_crate * self.apple_mass_kg

    @property
    def full(self):
        """True when one more apple would exceed the crate capacity."""
        return self.weight_kg + self.apple_mass_kg > self.crate_capacity_kg + 1e-9

    def nearest_station(self, x, y, radius):
        """The station within radius of (x, y), or None."""
        best = min(self.stations, key=lambda s: math.hypot(s.x - x, s.y - y))
        return best if math.hypot(best.x - x, best.y - y) <= radius else None

    def pick_one(self, station_name):
        """Move one apple from the row into the crate. False if the row is empty or crate full."""
        if self.remaining[station_name] <= 0 or self.full:
            return False
        self.remaining[station_name] -= 1
        self.apples_in_crate += 1
        return True

    def unload(self):
        """Empty the crate at the delivery point; returns the number of apples delivered."""
        count = self.apples_in_crate
        self.delivered += count
        self.apples_in_crate = 0
        return count
