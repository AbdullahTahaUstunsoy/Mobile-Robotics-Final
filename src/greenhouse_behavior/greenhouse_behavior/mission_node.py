"""Mission node: runs the greenhouse tour on its own (harvest, deliver, charge).

The decisions are in mission_logic.py; this node feeds it the topics below and turns its commands
into Nav2 goals and service calls. Start everything with one launch:
    ros2 launch greenhouse_navigation mission.launch.py

Services (std_srvs/Trigger):
    /mission/start           start the tour, or go on after a stop
    /mission/stop            cancel the goal and wait; the progress is kept
    /mission/return_to_dock  drive to the dock and stay there
Topics:
    /mission/go_to  std_msgs/String  in: place name (mission.yaml, or a lane name), then idle
    /mission/state  std_msgs/String  out, latched: JSON with state, target, next lane, battery...
Parameters:
    lanes      comma separated lane names, "all", or "" for the tour in mission.yaml
    autostart  start the tour as soon as Nav2 and the harvest node are ready
    log_dir    folder for the CSV files ("" = ~/.ros/mission_logs)

Two CSV files per run: <time>_goals.csv has one row per Nav2 goal, <time>_track.csv one row per
second (battery, position, crate) for the plots in the report.
"""

import csv
import json
import math
import os
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, CameraInfo
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from greenhouse_behavior.harvest_picking import fully_in_view
from greenhouse_behavior.mission_logic import (
    Cancel,
    Drive,
    Inputs,
    Lane,
    Mission,
    StartHarvest,
    StopHarvest,
    Unload,
)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AUTOSTART_DELAY = 5.0  # s after everything is available: Nav2 may still be activating
NAV_RESULTS = {
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
}
GOAL_COLUMNS = [
    "start_s",
    "duration_s",
    "state",
    "target",
    "result",
    "distance_m",
    "battery_start",
    "battery_end",
    "apples_in_crate",
    "apples_delivered",
]
TRACK_COLUMNS = ["time_s", "state", "battery", "charging", "x", "y", "apples", "delivered"]


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission")
        config_dir = os.path.join(get_package_share_directory("greenhouse_behavior"), "config")
        mission_file = self.declare_parameter(
            "mission_file", os.path.join(config_dir, "mission.yaml")
        ).value
        lanes_file = self.declare_parameter(
            "lanes_file", os.path.join(config_dir, "harvest_lanes.yaml")
        ).value
        wanted = self.declare_parameter("lanes", "").value
        self.autostart = self.declare_parameter("autostart", False).value
        self.max_reach = self.declare_parameter("max_reach", 1.0).value  # as in the harvest node
        log_dir = self.declare_parameter("log_dir", "").value
        low = self.declare_parameter("low_battery", 0.2).value
        capacity = self.declare_parameter("crate_capacity", 5).value

        config = yaml.safe_load(Path(mission_file).read_text())
        all_lanes = yaml.safe_load(Path(lanes_file).read_text())["harvest_lanes"]
        if wanted == "all":
            names = list(all_lanes)
        else:
            names = [n.strip() for n in wanted.split(",") if n.strip()] or config["tour"]
        unknown = [n for n in names if n not in all_lanes]
        if unknown:
            raise ValueError(f"Unknown lanes {unknown}, known: {list(all_lanes)}")

        self.places = {n: (v["x"], v["start_y"], v["yaw"]) for n, v in all_lanes.items()}
        self.places.update({n: tuple(pose) for n, pose in config.get("places", {}).items()})
        self.places["dock"] = tuple(config["dock"])
        self.places["delivery"] = tuple(config["delivery"])
        self.mission = Mission(
            [Lane(n, **all_lanes[n]) for n in names],
            self.places["delivery"],
            self.places["dock"],
            capacity=capacity,
            low_battery=low,
        )

        self.inputs = Inputs()
        self.position = None
        self.battery_seen = False
        self.image_size = None
        self.delivered = 0
        self.distance = 0.0  # m driven in total
        self.ready_since = None
        self.last_state = None

        # The running Nav2 goal. goal_id tells results of replaced goals apart from the new one's
        self.goal_id = 0
        self.goal_handle = None
        self.cancel_requested = False
        self.goal_row = None  # open row of the goals CSV

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        folder = Path(log_dir).expanduser() if log_dir else Path.home() / ".ros/mission_logs"
        folder.mkdir(parents=True, exist_ok=True)
        self.goals_file = (folder / f"{stamp}_goals.csv").open("w", newline="")
        self.track_file = (folder / f"{stamp}_track.csv").open("w", newline="")
        self.goals_csv = csv.DictWriter(self.goals_file, GOAL_COLUMNS)
        self.track_csv = csv.DictWriter(self.track_file, TRACK_COLUMNS)
        self.goals_csv.writeheader()
        self.track_csv.writeheader()

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.harvest_start = self.create_client(Trigger, "/harvest/start")
        self.harvest_stop = self.create_client(Trigger, "/harvest/stop")
        self.crate_unload = self.create_client(Trigger, "/crate/unload")

        self.create_subscription(BatteryState, "/battery_state", self.on_battery, 10)
        self.create_subscription(Detection2DArray, "/apple_detected", self.on_detections, 10)
        self.create_subscription(Bool, "/crate/full", self.on_crate_full, LATCHED)
        self.create_subscription(Int32, "/crate/apple_count", self.on_count, LATCHED)
        self.create_subscription(String, "/harvest/status", self.on_harvest_status, LATCHED)
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(String, "/mission/go_to", self.on_go_to, 10)
        self.state_pub = self.create_publisher(String, "/mission/state", LATCHED)
        self.create_service(Trigger, "/mission/start", self.start_callback)
        self.create_service(Trigger, "/mission/stop", self.stop_callback)
        self.create_service(Trigger, "/mission/return_to_dock", self.dock_callback)
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.every_second)
        self.get_logger().info(
            f"Mission ready, tour: {', '.join(names)}. Logs: {folder}/{stamp}_*"
        )

    # --- inputs -----------------------------------------------------------------------

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_battery(self, msg):
        self.battery_seen = True
        self.inputs.battery = msg.percentage
        self.inputs.charging = msg.power_supply_status in (
            BatteryState.POWER_SUPPLY_STATUS_CHARGING,
            BatteryState.POWER_SUPPLY_STATUS_FULL,
        )

    def on_camera_info(self, msg):
        self.image_size = (msg.width, msg.height)

    def on_detections(self, msg):
        self.inputs.ripe_in_view = sum(1 for d in msg.detections if self.can_pick(d))

    def can_pick(self, detection):
        """Ripe, in reach and fully in the image: the harvest node skips the others."""
        if not detection.results:
            return False
        result, box = detection.results[0], detection.bbox
        if result.hypothesis.class_id != "ripe":
            return False
        if not 0.0 < result.pose.pose.position.z <= self.max_reach:
            return False
        center = box.center.position
        return self.image_size is None or fully_in_view(
            center.x, center.y, box.size_x, box.size_y, *self.image_size
        )

    def on_crate_full(self, msg):
        self.inputs.crate_full = msg.data

    def on_count(self, msg):
        # Apples only leave the crate at the delivery point
        self.delivered += max(0, self.inputs.apples - msg.data)
        self.inputs.apples = msg.data

    def on_harvest_status(self, msg):
        # Only looked at in HARVEST; start_harvest() clears the result of the last harvest
        if msg.data in ("DONE", "CRATE_FULL", "FAILED"):
            self.inputs.harvest = msg.data

    def update_position(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return
        new = (t.translation.x, t.translation.y)
        if self.position is not None:
            step = math.dist(new, self.position)
            if step > 0.01:  # skip the jitter of the standing robot
                self.distance += step
                self.position = new
        else:
            self.position = new
        self.inputs.position = new

    # --- user commands ----------------------------------------------------------------

    def ready(self):
        """Why the mission cannot run yet, or None."""
        if not self.nav.server_is_ready():
            return "Nav2 is not running"
        if self.position is None:
            return "no robot position (map -> base_footprint)"
        if not self.battery_seen:
            return "no /battery_state"
        if not self.harvest_start.service_is_ready():
            return "no harvest node"
        return None

    def command(self, response, function, done):
        problem = self.ready()
        response.success = problem is None
        response.message = done if problem is None else f"Not ready: {problem}."
        if problem is None:
            self.inputs.now = self.now()
            self.execute(function(self.inputs))
        return response

    def start_callback(self, _request, response):
        self.autostart = False
        if self.mission.active:
            response.message = f"Already running ({self.mission.state.value})."
            return response
        return self.command(response, self.mission.start, "Mission started.")

    def stop_callback(self, _request, response):
        self.autostart = False
        self.inputs.now = self.now()
        self.execute(self.mission.stop(self.inputs))
        response.success = True
        response.message = "Mission stopped, /mission/start goes on."
        return response

    def dock_callback(self, _request, response):
        self.autostart = False
        return self.command(response, self.mission.return_to_dock, "Driving to the dock.")

    def on_go_to(self, msg):
        name = msg.data.strip()
        problem = self.ready()
        if name not in self.places:
            self.get_logger().error(f"Unknown place '{name}', known: {', '.join(self.places)}")
        elif problem:
            self.get_logger().error(f"Cannot go to {name}: {problem}.")
        else:
            self.autostart = False
            self.inputs.now = self.now()
            self.execute(self.mission.go_to(name, self.places[name], self.inputs))

    # --- main loop --------------------------------------------------------------------

    def tick(self):
        self.update_position()
        self.inputs.now = self.now()
        if self.autostart:
            if self.ready() is not None:
                self.ready_since = None
            elif self.ready_since is None:
                self.ready_since = self.inputs.now
            elif self.inputs.now - self.ready_since > AUTOSTART_DELAY:
                self.autostart = False
                self.execute(self.mission.start(self.inputs))
            return
        self.execute(self.mission.step(self.inputs))

    def execute(self, commands):
        actions = {
            Cancel: lambda _: self.cancel_goal(),
            Drive: self.send_goal,
            StartHarvest: lambda _: self.start_harvest(),
            StopHarvest: lambda _: self.harvest_stop.call_async(Trigger.Request()),
            Unload: lambda _: self.unload(),
        }
        for command in commands:
            actions[type(command)](command)
        if self.mission.state != self.last_state:
            self.log_state()
            self.last_state = self.mission.state
            self.publish_state()

    def log_state(self):
        m = self.mission
        text = (
            f"{m.state.value} (battery {self.inputs.battery:.0%}, "
            f"{self.inputs.apples} apples in the crate, {self.delivered} delivered)"
        )
        if m.error:
            self.get_logger().error(f"{text}: {m.error}")
            return
        self.get_logger().info(text)
        if m.state.value == "DONE":
            if m.failed_picks or m.skipped_lanes:
                self.get_logger().warning(
                    f"Tour done with {m.failed_picks} failed picks, "
                    f"skipped lanes: {', '.join(m.skipped_lanes) or 'none'}."
                )
            else:
                self.get_logger().info(f"Tour done, {self.delivered} apples delivered.")

    # --- Nav2 -------------------------------------------------------------------------

    def send_goal(self, drive):
        self.close_goal_row("canceled")  # if the new goal replaces a running one
        self.goal_id += 1
        self.goal_handle = None
        self.cancel_requested = False
        self.inputs.nav = None
        self.goal_row = {
            "start_s": self.now(),
            "state": self.mission.state.value,
            "target": drive.target,
            "distance_m": self.distance,
            "battery_start": round(self.inputs.battery, 4),
        }
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(drive.x)
        goal.pose.pose.position.y = float(drive.y)
        goal.pose.pose.orientation.z = math.sin(drive.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(drive.yaw / 2)
        self.get_logger().info(f"Goal: {drive.target} ({drive.x:.2f}, {drive.y:.2f})")
        goal_id = self.goal_id
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal_reply(goal_id, f))

    def on_goal_reply(self, goal_id, future):
        handle = future.result()
        if goal_id != self.goal_id:
            if handle.accepted:
                handle.cancel_goal_async()  # replaced before Nav2 answered
            return
        if not handle.accepted:
            self.finish_goal("failed")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_goal_result(goal_id, f))
        if self.cancel_requested:
            handle.cancel_goal_async()

    def on_goal_result(self, goal_id, future):
        if goal_id == self.goal_id:
            self.finish_goal(NAV_RESULTS.get(future.result().status, "failed"))

    def finish_goal(self, result):
        self.goal_handle = None
        self.close_goal_row(result)
        self.inputs.nav = result

    def cancel_goal(self):
        self.cancel_requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    # --- harvest and crate ------------------------------------------------------------

    def start_harvest(self):
        self.inputs.harvest = None
        self.harvest_start.call_async(Trigger.Request()).add_done_callback(self.on_harvest_reply)

    def on_harvest_reply(self, future):
        reply = future.result()
        if not reply.success:
            self.get_logger().warning(f"Harvest refused: {reply.message}")
            self.inputs.harvest = "CRATE_FULL" if "full" in reply.message.lower() else "FAILED"

    def unload(self):
        self.inputs.unload = None
        self.crate_unload.call_async(Trigger.Request()).add_done_callback(self.on_unload_reply)

    def on_unload_reply(self, future):
        reply = future.result()
        if not reply.success:
            self.get_logger().warning(f"Unload failed: {reply.message}")
        self.inputs.unload = reply.success

    # --- state topic and CSV ----------------------------------------------------------

    def every_second(self):
        self.publish_state()
        if self.position is None or not self.battery_seen:
            return
        self.track_csv.writerow(
            {
                "time_s": round(self.now(), 1),
                "state": self.mission.state.value,
                "battery": round(self.inputs.battery, 4),
                "charging": int(self.inputs.charging),
                "x": round(self.inputs.position[0], 3),
                "y": round(self.inputs.position[1], 3),
                "apples": self.inputs.apples,
                "delivered": self.delivered,
            }
        )
        self.track_file.flush()

    def publish_state(self):
        m = self.mission
        following = m.lanes[m.lane_index + 1 :]
        state = {
            "state": m.state.value,
            "target": self.goal_row["target"] if self.goal_row else None,
            "lane": m.lane.name if m.lane else None,
            "next_lane": following[0].name if following else None,
            "battery": round(self.inputs.battery, 3),
            "apples": self.inputs.apples,
            "delivered": self.delivered,
            "failed_picks": m.failed_picks,
            "skipped_lanes": m.skipped_lanes,
            "error": m.error,
        }
        self.state_pub.publish(String(data=json.dumps(state)))

    def close_goal_row(self, result):
        if self.goal_row is None:
            return
        row, self.goal_row = self.goal_row, None
        row["duration_s"] = round(self.now() - row["start_s"], 1)
        row["start_s"] = round(row["start_s"], 1)
        row["distance_m"] = round(self.distance - row["distance_m"], 2)
        row["result"] = result
        row["battery_end"] = round(self.inputs.battery, 4)
        row["apples_in_crate"] = self.inputs.apples
        row["apples_delivered"] = self.delivered
        self.goals_csv.writerow(row)
        self.goals_file.flush()

    def close(self):
        self.close_goal_row("interrupted")
        self.goals_file.close()
        self.track_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
