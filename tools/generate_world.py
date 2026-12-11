"""Generate the greenhouse complex Gazebo world (src/greenhouse_bringup/worlds/greenhouse_complex.sdf).

Layout (world frame, metres; x east, y north). Outer walls enclose x = [0, 16], y = [-7, 7].

    y=7  +-----------+------------------------------+
         | CHARGING  |  GREENHOUSE HALL A (4 rows)  |
         | STATION   |                              |
    y=1  +--door-----+----------------door----------+
         |              MAIN CORRIDOR               |
    y=-1 +--door-----+------door--------------------+
         | DELIVERY  |  GREENHOUSE HALL B (3 rows   |
         | POINT     |   + water tank)              |
    y=-7 +-----------+------------------------------+
         x=0        x=4                           x=16

Hall A and hall B look alike on purpose (localization aliasing), but differ in row count, door
position and the water tank, so AMCL can still tell them apart.

Planters are solid boxes up to 0.30 m, so the lidar scan plane (~0.23 m) sees them as walls.

Apples hang at random on both faces of every row: ripe red ones (apple_*) to harvest and unripe
yellow-green ones (unripe_*) to leave. The script also writes the harvest lanes (where the robot
drives along each row face) to src/greenhouse_behavior/config/harvest_lanes.yaml.

Run from the repository root:
    python3 tools/generate_world.py
"""

import math
import random
from pathlib import Path

OUTPUT = (
    Path(__file__).resolve().parent.parent
    / "src"
    / "greenhouse_bringup"
    / "worlds"
    / "greenhouse_complex.sdf"
)

WALL_HEIGHT = 1.0
WALL_THICKNESS = 0.15

X_MIN, X_MAX = 0.0, 16.0
Y_MIN, Y_MAX = -7.0, 7.0
CORRIDOR_NORTH, CORRIDOR_SOUTH = 1.0, -1.0
ROOM_DIVIDER_X = 4.0

# Doors in the corridor walls: (x_start, x_end)
NORTH_DOORS = [(1.5, 3.0), (9.0, 10.5)]  # charging station, hall A
SOUTH_DOORS = [(1.5, 3.0), (6.0, 7.5)]  # delivery point, hall B

ROW_LENGTH = 3.0
ROW_WIDTH = 0.4
ROW_PITCH = 2.2  # 1.8 m free aisle between rows
HALL_A_ROWS_X = [6.0 + i * ROW_PITCH for i in range(4)]
HALL_B_ROWS_X = [6.0 + i * ROW_PITCH for i in range(3)]
HALL_A_ROWS_Y = (2.8 + 5.8) / 2  # rows span y = [2.8, 5.8]
HALL_B_ROWS_Y = -HALL_A_ROWS_Y  # rows span y = [-5.8, -2.8]

FOLIAGE_WIDTH = ROW_WIDTH - 0.05

# Apples hang at random on both long faces of every row (seeded, so the world file is
# reproducible and CI can compare it). Bottoms at z >= 0.32 m stay above the lidar scan plane
# (~0.23 m), so the saved map stays valid; the side camera (0.40 m high, looking right) sees
# z = 0.20..0.60 m at HARVEST_STANDOFF from the row.
APPLE_SEED = 11
APPLE_RADIUS = 0.04  # ~0.15 kg apple
APPLES_PER_FACE = (2, 5)  # min, max
RIPE_PROBABILITY = 0.65
APPLE_Z_RANGE = (0.36, 0.54)
APPLE_MIN_GAP = 0.12  # centre to centre, so apples do not overlap
FOLIAGE_LENGTH = ROW_LENGTH - 0.2

# Harvest lanes: the robot drives along a row face with the row on its right (where the camera
# looks): north along the west face, south along the east face, HARVEST_STANDOFF from the planter.
# Written to HARVEST_LANES_FILE in the map frame (map = world - MAP_ORIGIN).
HARVEST_STANDOFF = 0.45
MAP_ORIGIN = (0.9, 4.0)  # charging dock in the world frame
HARVEST_LANES_FILE = (
    Path(__file__).resolve().parent.parent
    / "src"
    / "greenhouse_behavior"
    / "config"
    / "harvest_lanes.yaml"
)

RIPE_COLOR = "0.80 0.06 0.05 1"
UNRIPE_COLOR = "0.55 0.85 0.05 1"  # yellow-green: hue well apart from the foliage

WALL_COLOR = "0.85 0.85 0.82 1"
PLANTER_COLOR = "0.45 0.30 0.18 1"
FOLIAGE_COLOR = "0.15 0.45 0.15 1"
METAL_COLOR = "0.55 0.58 0.62 1"
WOOD_COLOR = "0.62 0.45 0.25 1"


def material(rgba):
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>"


def box_link(name, size, rgba, pose="0 0 0 0 0 0", collide=True):
    sx, sy, sz = size
    geometry = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    collision = f'<collision name="collision">{geometry}</collision>' if collide else ""
    return f"""      <link name="{name}">
        <pose>{pose}</pose>
        {collision}
        <visual name="visual">{geometry}{material(rgba)}</visual>
      </link>
"""


def static_model(name, x, y, links, yaw=0.0):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose>
{"".join(links)}    </model>
"""


def wall(name, x0, y0, x1, y1):
    """Axis-aligned wall segment from (x0, y0) to (x1, y1)."""
    length = abs(x1 - x0) + abs(y1 - y0) + WALL_THICKNESS
    horizontal = abs(x1 - x0) > abs(y1 - y0)
    size = (
        (length, WALL_THICKNESS, WALL_HEIGHT)
        if horizontal
        else (
            WALL_THICKNESS,
            length,
            WALL_HEIGHT,
        )
    )
    link = box_link("link", size, WALL_COLOR, pose=f"0 0 {WALL_HEIGHT / 2} 0 0 0")
    return static_model(name, (x0 + x1) / 2, (y0 + y1) / 2, [link])


def wall_with_doors(name, y, doors):
    """Horizontal wall along y from X_MIN to X_MAX with gaps for the doors."""
    models = []
    x = X_MIN
    for i, (door_start, door_end) in enumerate(doors + [(X_MAX, X_MAX)]):
        if door_start > x:
            models.append(wall(f"{name}_{i}", x, y, door_start, y))
        x = door_end
    return models


def planter_row(name, x, y):
    planter = box_link(
        "planter", (ROW_WIDTH, ROW_LENGTH, 0.3), PLANTER_COLOR, pose="0 0 0.15 0 0 0"
    )
    foliage = box_link(
        "foliage", (FOLIAGE_WIDTH, ROW_LENGTH - 0.2, 0.6), FOLIAGE_COLOR, pose="0 0 0.6 0 0 0"
    )
    return static_model(name, x, y, [planter, foliage])


def apple(name, x, y, z, ripe):
    """One apple as its own static model, so the harvest can remove it by name."""
    geometry = f"<geometry><sphere><radius>{APPLE_RADIUS}</radius></sphere></geometry>"
    link = f"""      <link name="link">
        <pose>0 0 {z} 0 0 0</pose>
        <collision name="collision">{geometry}</collision>
        <visual name="visual">{geometry}{material(RIPE_COLOR if ripe else UNRIPE_COLOR)}</visual>
      </link>
"""
    return static_model(name, x, y, [link])


def rows():
    """(name, x, y) of every planter row in the world frame."""
    return [(f"hall_a_row_{i}", x, HALL_A_ROWS_Y) for i, x in enumerate(HALL_A_ROWS_X)] + [
        (f"hall_b_row_{i}", x, HALL_B_ROWS_Y) for i, x in enumerate(HALL_B_ROWS_X)
    ]


def faces():
    """(lane name, row x, row y, side) for both long faces of every row; side -1 = west, +1 = east."""
    return [
        (f"{row.replace('_row_', '')}_{'west' if side < 0 else 'east'}", x, y, side)
        for row, x, y in rows()
        for side in (-1, 1)
    ]


def apples():
    """Ripe (apple_<lane>_<i>, red) and unripe (unripe_<lane>_<i>, green) apples at random places.

    Each apple centre sits half a radius inside the foliage face, so it hangs on the leaves.
    """
    rng = random.Random(APPLE_SEED)
    models = []
    half = FOLIAGE_LENGTH / 2 - APPLE_RADIUS - 0.05
    for lane, row_x, row_y, side in faces():
        x = round(row_x + side * (FOLIAGE_WIDTH / 2 + APPLE_RADIUS / 2), 3)
        placed = []
        for _ in range(rng.randint(*APPLES_PER_FACE)):
            for _attempt in range(100):
                y = round(row_y + rng.uniform(-half, half), 3)
                z = round(rng.uniform(*APPLE_Z_RANGE), 3)
                if all(math.hypot(y - py, z - pz) >= APPLE_MIN_GAP for py, pz in placed):
                    break
            else:
                continue
            placed.append((y, z))
        placed.sort()  # number the apples along the row
        ripe_count = unripe_count = 0
        for y, z in placed:
            if rng.random() < RIPE_PROBABILITY:
                ripe_count += 1
                models.append(apple(f"apple_{lane}_{ripe_count}", x, y, z, True))
            else:
                unripe_count += 1
                models.append(apple(f"unripe_{lane}_{unripe_count}", x, y, z, False))
    return models


def harvest_lanes_yaml():
    """Harvest lanes in the map frame: start and end of the drive along each row face."""
    lines = [
        "# GENERATED by tools/generate_world.py - edit the script, not this file.",
        "# Harvest lanes in the map frame (map = world - (0.9, 4.0)): the robot drives from start",
        "# to end along a row face with the row on its right, where the camera looks.",
        "# yaw: pi/2 = north (west face of a row), -pi/2 = south (east face).",
        "harvest_lanes:",
    ]
    half = FOLIAGE_LENGTH / 2
    for lane, row_x, row_y, side in faces():
        x = row_x + side * (ROW_WIDTH / 2 + HARVEST_STANDOFF) - MAP_ORIGIN[0]
        y0, y1 = row_y - half - MAP_ORIGIN[1], row_y + half - MAP_ORIGIN[1]
        if side > 0:  # east face: drive south
            y0, y1 = y1, y0
        yaw = 1.5708 if side < 0 else -1.5708
        lines.append(f"  {lane}: {{x: {x:.2f}, start_y: {y0:.2f}, end_y: {y1:.2f}, yaw: {yaw}}}")
    return "\n".join(lines) + "\n"


def charging_dock():
    """Dock against the west wall of the charging room; the robot parks with its back to it."""
    base = box_link("dock", (0.25, 0.6, 0.35), METAL_COLOR, pose="0.125 0 0.175 0 0 0")
    stripe = box_link(
        "stripe", (0.01, 0.6, 0.08), "0.95 0.75 0.05 1", pose="0.255 0 0.25 0 0 0", collide=False
    )
    # Floor marking where the robot parks (visual only, 1 mm high)
    pad = box_link(
        "pad", (0.8, 0.6, 0.001), "0.95 0.75 0.05 1", pose="0.75 0 0.0005 0 0 0", collide=False
    )
    return static_model("charging_dock", X_MIN + 0.075, 4.0, [base, stripe, pad])


def delivery_point():
    """Collection table on the west wall of the delivery room and a floor marking in front of it."""
    table = box_link("table", (0.8, 1.2, 0.7), WOOD_COLOR, pose="0.4 0 0.35 0 0 0")
    pad = box_link(
        "pad", (0.8, 0.8, 0.001), "0.2 0.5 0.9 1", pose="1.3 0 0.0005 0 0 0", collide=False
    )
    return static_model("delivery_point", X_MIN + 0.075, -4.0, [table, pad])


def water_tank():
    geometry = "<geometry><cylinder><radius>0.6</radius><length>1.2</length></cylinder></geometry>"
    link = f"""      <link name="tank">
        <pose>0 0 0.6 0 0 0</pose>
        <collision name="collision">{geometry}</collision>
        <visual name="visual">{geometry}{material("0.2 0.35 0.7 1")}</visual>
      </link>
"""
    return static_model("water_tank", 14.0, -4.0, [link])


def furniture():
    return [
        # Charging room: storage shelf on the north wall
        static_model(
            "storage_shelf",
            2.8,
            6.55,
            [box_link("link", (1.6, 0.5, 1.2), METAL_COLOR, "0 0 0.6 0 0 0")],
        ),
        # Hall A: potting table in the free east end
        static_model(
            "potting_table",
            14.5,
            5.5,
            [box_link("link", (1.2, 0.8, 0.8), WOOD_COLOR, "0 0 0.4 0 0 0")],
        ),
        # Delivery room: stacked empty crates in the south-east corner
        static_model(
            "crate_stack",
            3.2,
            -6.3,
            [box_link("link", (0.8, 0.8, 0.9), WOOD_COLOR, "0 0 0.45 0 0 0")],
        ),
        # Corridor: cabinet against the south wall (narrows the corridor a little)
        static_model(
            "tool_cabinet",
            12.5,
            -0.7,
            [box_link("link", (0.6, 0.4, 1.0), "0.7 0.15 0.1 1", "0 0 0.5 0 0 0")],
        ),
    ]


def build_world():
    models = []
    # Outer walls
    models += [
        wall("wall_west", X_MIN, Y_MIN, X_MIN, Y_MAX),
        wall("wall_east", X_MAX, Y_MIN, X_MAX, Y_MAX),
        wall("wall_north", X_MIN, Y_MAX, X_MAX, Y_MAX),
        wall("wall_south", X_MIN, Y_MIN, X_MAX, Y_MIN),
    ]
    # Corridor walls with doors, and the walls between the small rooms and the halls
    models += wall_with_doors("wall_corridor_north", CORRIDOR_NORTH, NORTH_DOORS)
    models += wall_with_doors("wall_corridor_south", CORRIDOR_SOUTH, SOUTH_DOORS)
    models.append(
        wall("wall_divider_north", ROOM_DIVIDER_X, CORRIDOR_NORTH, ROOM_DIVIDER_X, Y_MAX)
    )
    models.append(
        wall("wall_divider_south", ROOM_DIVIDER_X, Y_MIN, ROOM_DIVIDER_X, CORRIDOR_SOUTH)
    )

    models += [planter_row(name, x, y) for name, x, y in rows()]
    models += apples()
    models += [charging_dock(), delivery_point(), water_tank()]
    models += furniture()

    return f"""<?xml version="1.0"?>
<!-- GENERATED by tools/generate_world.py - edit the script, not this file.
     Greenhouse complex: charging station, greenhouse halls A (4 rows) and B (3 rows + water tank),
     harvest delivery point and the main corridor that connects them. The robot starts at the
     charging dock: x=0.9, y=4.0, yaw=0. -->
<sdf version="1.9">
  <world name="greenhouse_complex">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.85 0.95 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>8 0 15 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          {material("0.55 0.55 0.52 1")}
        </visual>
      </link>
    </model>

{"".join(models)}  </world>
</sdf>
"""


if __name__ == "__main__":
    OUTPUT.write_text(build_world())
    print(f"wrote {OUTPUT}")
    HARVEST_LANES_FILE.write_text(harvest_lanes_yaml())
    print(f"wrote {HARVEST_LANES_FILE}")
