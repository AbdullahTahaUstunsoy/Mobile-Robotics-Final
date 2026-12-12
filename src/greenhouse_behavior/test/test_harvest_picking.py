"""Unit tests for apple picking (world apples, camera -> world, matching, crate)."""

import math
from pathlib import Path

import pytest
from greenhouse_behavior.harvest_picking import (
    CRATE_X,
    Crate,
    Orchard,
    base_to_world,
    camera_to_world,
    fully_in_view,
    load_apples,
    load_table,
    parse_robot_pose,
    rotate,
    table_slot,
)

WORLD = Path(__file__).resolve().parents[2] / "greenhouse_bringup" / "worlds"
APPLES = load_apples((WORLD / "greenhouse_complex.sdf").read_text())


def quat_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


# As in camera.xacro: camera_link turned to the robot's right (yaw -90 deg), and the optical
# frame (z forward, x right, y down) rotated by rpy (-90, 0, -90) deg from camera_link
OPTICAL_RIGHT = quat_mul(quat_rpy(0, 0, -math.pi / 2), quat_rpy(-math.pi / 2, 0, -math.pi / 2))


def test_world_has_the_generated_apples():
    assert sum(a.ripe for a in APPLES.values()) == 40
    assert sum(not a.ripe for a in APPLES.values()) == 17
    apple = APPLES["apple_hall_a2_west_1"]
    assert (apple.x, apple.y) == (10.205, 3.51)
    assert apple.z == pytest.approx(0.481)


def test_rotate_identity_and_quarter_turn():
    assert rotate((0, 0, 0, 1), (1, 2, 3)) == pytest.approx((1, 2, 3))
    s = math.sqrt(0.5)
    assert rotate((0, 0, s, s), (1, 0, 0)) == pytest.approx((0, 1, 0))  # +90 deg about z


def test_camera_point_to_world():
    camera = ((0.0, -0.12, 0.40), OPTICAL_RIGHT)
    # Apple 0.5 m in front of a right-looking camera on a robot at (2, 3) facing north
    world = camera_to_world((0.0, 0.0, 0.5), camera, (2.0, 3.0, math.pi / 2))
    # Right of a north-facing robot is east: x grows
    assert world == pytest.approx((2.0 + 0.12 + 0.5, 3.0, 0.40), abs=1e-6)


def test_nearest_ripe_skips_unripe_picked_and_far():
    orchard = Orchard(APPLES)
    apple = APPLES["apple_hall_a2_west_1"]
    near = (apple.x + 0.05, apple.y, apple.z)
    assert orchard.nearest_ripe(near, 0.2).name == "apple_hall_a2_west_1"
    orchard.pick("apple_hall_a2_west_1")
    found = orchard.nearest_ripe(near, 0.2)
    assert found is None or found.name != "apple_hall_a2_west_1"
    assert orchard.nearest_ripe((0.0, 0.0, 0.0), 0.2) is None
    unripe = next(a for a in APPLES.values() if not a.ripe)
    hit = orchard.nearest_ripe((unripe.x, unripe.y, unripe.z), 0.05)
    assert hit is None or hit.ripe
    assert orchard.ripe_left() == 39


def test_crate_spots_full_and_unload():
    crate = Crate(capacity=5)
    assert crate.next_spot() == pytest.approx((CRATE_X + 0.06, 0.045))
    for i in range(5):
        crate.add(f"crate_apple_{i}")
    assert crate.full
    assert crate.unload() == [f"crate_apple_{i}" for i in range(5)]
    assert (crate.count, crate.delivered, crate.full) == (0, 5, False)


def test_base_to_world_rotates_with_the_robot():
    assert base_to_world(-0.145, 0.0, (1.0, 1.0, math.pi)) == pytest.approx((1.145, 1.0))


def test_parse_robot_pose_from_gz_output():
    text = """pose {
  name: "apple_hall_a0_west_1"
  position { x: 9 y: 9 }
}
pose {
  name: "greenhouse_bot"
  id: 12
  position {
    x: 4.5
    y: -1.25
    z: 0.05
  }
  orientation {
    z: 0.70710678
    w: 0.70710678
  }
}
pose {
  name: "lidar_link"
}"""
    x, y, yaw = parse_robot_pose(text, "greenhouse_bot")
    assert (x, y) == (4.5, -1.25)
    assert yaw == pytest.approx(math.pi / 2)
    assert parse_robot_pose("", "greenhouse_bot") is None


def test_closest_ripe_reports_distance_beyond_tolerance():
    orchard = Orchard(APPLES)
    apple = APPLES["apple_hall_a2_west_1"]
    near, d = orchard.closest_ripe((apple.x + 0.5, apple.y, apple.z))
    assert near is not None and d <= 0.5 + 1e-9
    assert orchard.nearest_ripe((apple.x + 0.5, apple.y, apple.z), 0.2) is None


def test_fully_in_view_rejects_apples_cut_by_the_border():
    assert fully_in_view(320, 240, 40, 40, 640, 480)
    assert not fully_in_view(15, 240, 40, 40, 640, 480)  # cut on the left
    assert not fully_in_view(320, 470, 40, 40, 640, 480)  # cut at the bottom


def test_delivery_table_and_slots():
    table = load_table((WORLD / "greenhouse_complex.sdf").read_text())
    # world: delivery_point model at (0.075, -4.0), table link +0.4 m, box 0.8 x 1.2 x 0.7
    assert (table.x, table.y, table.top_z) == pytest.approx((0.475, -4.0, 0.7))
    slots = [table_slot(table, i) for i in range(40)]
    assert len(set(slots)) == 40  # every delivered apple gets its own spot
    for x, y, z in slots:
        assert abs(x - table.x) < table.size_x / 2 and abs(y - table.y) < table.size_y / 2
        assert z == pytest.approx(0.74)
