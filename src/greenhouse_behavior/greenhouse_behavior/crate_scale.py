"""Crate scale: turns the crate force/torque readings into the load weight (ROS-free, for tests).

The sensor on crate_joint measures the crate itself plus the apples in it. While the robot
accelerates or turns, the apples roll against the walls and the vertical force swings by about
one apple (measured in the simulation: -7.8 to -11.2 N for three apples, -9.3 N at rest). A
median over the last `window_s` seconds removes those swings; a mean would not.
"""

import statistics
from collections import deque

GRAVITY = 9.8  # gz sim default


class CrateScale:
    def __init__(self, crate_mass_kg=0.5, apple_mass_kg=0.15, full_weight_kg=0.75, window_s=1.0):
        self.crate_mass_kg = crate_mass_kg
        self.apple_mass_kg = apple_mass_kg
        self.full_weight_kg = full_weight_kg
        self.window_s = window_s
        self.samples = deque()  # (time_s, load_kg)

    def add_force(self, time_s, force_z):
        """Add one reading. force_z is the vertical force on the crate (negative = pushing down)."""
        self.add_load(time_s, -force_z / GRAVITY - self.crate_mass_kg)

    def add_load(self, time_s, load_kg):
        """Add one load reading in kg (the crate's own mass already removed)."""
        if self.samples and time_s < self.samples[-1][0]:
            self.samples.clear()  # sim time went back (world reset)
        self.samples.append((time_s, load_kg))
        while self.samples[0][0] < time_s - self.window_s:
            self.samples.popleft()

    def weight(self):
        """Filtered load in kg, never negative; None before the first reading."""
        if not self.samples:
            return None
        return max(0.0, statistics.median(load for _, load in self.samples))

    def apple_count(self):
        """Number of apples the load corresponds to."""
        weight = self.weight()
        return 0 if weight is None else round(weight / self.apple_mass_kg)

    def is_full(self):
        """Full from half an apple below the full weight on, so noise cannot hide the last apple."""
        weight = self.weight()
        return weight is not None and weight >= self.full_weight_kg - self.apple_mass_kg / 2
