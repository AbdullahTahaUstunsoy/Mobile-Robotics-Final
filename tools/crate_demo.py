"""Try the crate and its weight sensor: drop apples into the crate, then drive with Nav2.

Start the simulation and the weight node first (two terminals, workspace sourced):
    ros2 launch greenhouse_navigation navigation.launch.py
    ros2 launch greenhouse_behavior crate_weight.launch.py
Then, from the repository root:
    python3 tools/crate_demo.py                 # 5 apples, then drive to hall_a_row_0
    python3 tools/crate_demo.py --apples 3      # fewer apples: the crate must not be full
    python3 tools/crate_demo.py --no-drive      # only drop the apples
    python3 tools/crate_demo.py --goal 9.0 0.3  # drive somewhere else (map frame)

Every apple must add 0.15 kg, /crate/full must turn true at the 5th apple, and the weight must
stay the same while driving (the apples stay in the crate). The script prints PASS or FAIL and
exits with 0 or 1. Run it again on the same robot and it adds more apples to the crate.
"""

import argparse
import math
import re
import subprocess
import sys
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32

WORLD = "greenhouse_complex"
APPLE_KG = 0.15
FULL_AT = 5  # apples, full_weight_kg 0.75
TOLERANCE_KG = 0.03
CRATE_X = -0.145  # crate centre in base_link (crate.xacro)
# Drop spots around the crate centre: 4 corners + middle fit 5 apples on the floor
SPOTS = [(0.06, 0.045), (-0.06, 0.045), (0.06, -0.045), (-0.06, -0.045), (0.0, 0.0)]
DROP_Z = 0.32  # m above ground; the crate floor is at 0.21 m

APPLE_SDF = (
    '<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><link name="link">'
    "<inertial><mass>{mass}</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz>"
    "</inertia></inertial>"
    '<collision name="collision"><geometry><sphere><radius>0.04</radius></sphere></geometry>'
    "</collision>"
    '<visual name="visual"><geometry><sphere><radius>0.04</radius></sphere></geometry>'
    "<material><ambient>0.8 0.05 0.05 1</ambient><diffuse>0.8 0.05 0.05 1</diffuse></material>"
    "</visual></link></model></sdf>"
)


def gz(*args, timeout=10):
    return subprocess.run(["gz", *args], capture_output=True, text=True, timeout=timeout).stdout


def robot_pose():
    """Robot x, y, yaw in the Gazebo world (gz service create ignores relative_to)."""
    out = gz("topic", "-e", "-t", f"/world/{WORLD}/pose/info", "-n", "1")
    block = out.split('name: "greenhouse_bot"', 1)[1].split("pose {", 1)[0]
    position, orientation = block.split("orientation", 1)

    def value(key, text, default=0.0):
        match = re.search(rf"\b{key}: (\S+)", text)
        return float(match.group(1)) if match else default

    yaw = 2 * math.atan2(value("z", orientation), value("w", orientation, 1.0))
    return value("x", position), value("y", position), yaw


def drop_apple(name, spot):
    x, y, yaw = robot_pose()
    cx, cy = CRATE_X + spot[0], spot[1]
    wx = x + cx * math.cos(yaw) - cy * math.sin(yaw)
    wy = y + cx * math.sin(yaw) + cy * math.cos(yaw)
    sdf = APPLE_SDF.format(name=name, mass=APPLE_KG).replace('"', '\\"')
    reply = gz(
        "service", "-s", f"/world/{WORLD}/create",
        "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
        "--req", f'sdf: "{sdf}" pose: {{position: {{x: {wx}, y: {wy}, z: {DROP_Z}}}}}',
    )  # fmt: skip
    return "true" in reply


class Demo:
    def __init__(self):
        self.node = rclpy.create_node("crate_demo")
        self.weight = None
        self.full = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Float32, "/crate/weight", self.on_weight, 10)
        self.node.create_subscription(Bool, "/crate/full", self.on_full, latched)
        self.failures = []

    def on_weight(self, msg):
        self.weight = msg.data

    def on_full(self, msg):
        self.full = msg.data

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def check(self, ok, text):
        print(f"  [{'ok' if ok else 'FAIL'}] {text}", flush=True)
        if not ok:
            self.failures.append(text)

    def wait_for_crate(self):
        print(
            "Waiting for /crate/weight and /crate/full (is crate_weight running?)...", flush=True
        )
        end = time.time() + 30
        while (self.weight is None or self.full is None) and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        if self.weight is None or self.full is None:
            sys.exit(
                "No crate topics. Start navigation.launch.py and crate_weight.launch.py first."
            )

    def drop_apples(self, count):
        start = self.weight
        print(f"Crate before: {start:.2f} kg, full={self.full}", flush=True)
        stamp = int(time.time())
        first_spot = round(start / APPLE_KG)  # apples already in the crate keep their spots
        for i in range(count):
            if not drop_apple(f"crate_apple_{stamp}_{i}", SPOTS[(first_spot + i) % len(SPOTS)]):
                sys.exit("gz service create failed: is the simulation running?")
            self.spin_for(3.0)  # the apple falls, then 1 s median window
            expected = start + (i + 1) * APPLE_KG
            apples = round(self.weight / APPLE_KG)
            self.check(
                abs(self.weight - expected) < TOLERANCE_KG,
                f"apple {i + 1}: {self.weight:.2f} kg (expected {expected:.2f}), full={self.full}",
            )
            self.check(self.full == (apples >= FULL_AT), f"full={self.full} with {apples} apples")

    def drive(self, x, y):
        client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
        if not client.wait_for_server(timeout_sec=30):
            sys.exit("No /navigate_to_pose: is navigation.launch.py running?")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = 0.7071, 0.7071
        before, full_before = self.weight, self.full
        print(f"Driving to ({x}, {y}) with Nav2, crate {before:.2f} kg...", flush=True)

        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent)
        if not sent.result().accepted:
            sys.exit("Nav2 rejected the goal.")
        result = sent.result().get_result_async()
        weights, full_values, last_print = [], set(), time.time()
        while not result.done():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            weights.append(self.weight)
            full_values.add(self.full)
            if time.time() - last_print > 5:
                last_print = time.time()
                print(f"  driving: {self.weight:.2f} kg, full={self.full}", flush=True)

        status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(result.result().status, "?")
        self.check(status == "SUCCEEDED", f"Nav2 goal {status}")
        self.check(
            max(abs(w - before) for w in weights) < TOLERANCE_KG,
            f"weight while driving {min(weights):.2f}..{max(weights):.2f} kg (before {before:.2f})",
        )
        self.check(full_values == {full_before}, f"/crate/full stayed {full_before}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--apples", type=int, default=5, help="apples to drop (default 5)")
    parser.add_argument("--no-drive", action="store_true", help="only drop the apples")
    parser.add_argument(
        "--goal", type=float, nargs=2, default=(4.0, 0.3), metavar=("X", "Y"),
        help="Nav2 goal in the map frame (default: hall_a_row_0, 4.0 0.3)",
    )  # fmt: skip
    args = parser.parse_args()

    rclpy.init()
    demo = Demo()
    try:
        demo.wait_for_crate()
        demo.drop_apples(args.apples)
        if not args.no_drive:
            demo.drive(*args.goal)
    finally:
        demo.node.destroy_node()
        rclpy.shutdown()

    if demo.failures:
        print(f"FAIL: {len(demo.failures)} check(s) failed", flush=True)
        sys.exit(1)
    print("PASS", flush=True)


if __name__ == "__main__":
    main()
