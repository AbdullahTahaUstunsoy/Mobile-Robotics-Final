"""Simulated harvest node: picks apples at planter rows into a crate on the robot.

No camera: the robot has to stand at a known harvest station (an aisle next to a row,
in the map frame) and each call of /harvest/start picks that row apple by apple.

Services (std_srvs/Trigger):
    /harvest/start   start harvesting the row at the robot's current station
    /crate/unload    empty the crate (only at the delivery point)
Topics:
    /crate/weight    std_msgs/Float32  crate weight in kg
    /crate/full      std_msgs/Bool     True when one more apple would not fit
    /harvest/status  std_msgs/String   IDLE | HARVESTING <row> | DONE <row> | CRATE_FULL <row>
                     (DONE = row empty, CRATE_FULL = crate full with apples left in the row,
                      DONE <row> CRATE_FULL = both)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from greenhouse_behavior.harvest_model import HarvestModel, Station
from greenhouse_behavior.harvest_sound import make_player


class HarvestNode(Node):
    def __init__(self):
        super().__init__("harvest_node")

        names = self.declare_parameter("station_names", [""]).value
        xs = self.declare_parameter("station_x", [0.0]).value
        ys = self.declare_parameter("station_y", [0.0]).value
        if not (len(names) == len(xs) == len(ys)) or not names[0]:
            raise ValueError("station_names, station_x and station_y must have the same length")

        self.station_radius = self.declare_parameter("station_radius", 0.6).value
        self.delivery_x = self.declare_parameter("delivery_x", 1.1).value
        self.delivery_y = self.declare_parameter("delivery_y", -8.0).value
        self.delivery_radius = self.declare_parameter("delivery_radius", 0.8).value
        seconds_per_apple = self.declare_parameter("seconds_per_apple", 1.0).value

        self.model = HarvestModel(
            stations=[Station(n, x, y) for n, x, y in zip(names, xs, ys, strict=True)],
            apples_per_row=self.declare_parameter("apples_per_row", 5).value,
            apple_mass_kg=self.declare_parameter("apple_mass_kg", 0.2).value,
            crate_capacity_kg=self.declare_parameter("crate_capacity_kg", 3.0).value,
        )
        self.current_row = None  # name of the row being harvested, None when idle
        self.sound = make_player(
            self.declare_parameter("play_sound", False).value, self.get_logger()
        )

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.weight_pub = self.create_publisher(Float32, "/crate/weight", 10)
        self.full_pub = self.create_publisher(Bool, "/crate/full", 10)
        self.status_pub = self.create_publisher(String, "/harvest/status", 10)

        self.create_service(Trigger, "/harvest/start", self.start_callback)
        self.create_service(Trigger, "/crate/unload", self.unload_callback)

        self.create_timer(seconds_per_apple, self.harvest_step)
        self.create_timer(1.0, self.publish_crate)

        self.publish_status("IDLE")
        self.get_logger().info(f"Harvest ready: {len(names)} rows, crate empty.")

    def robot_position(self):
        """(x, y) of base_footprint in the map frame, or None if the TF is not available."""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def start_callback(self, request, response):
        response.success = False
        if self.current_row is not None:
            response.message = f"Already harvesting {self.current_row}."
            return response
        if self.model.full:
            response.message = "Crate is full: unload at the delivery point first."
            return response
        position = self.robot_position()
        if position is None:
            response.message = "Robot pose unknown (no map -> base_footprint TF)."
            return response
        station = self.model.nearest_station(*position, self.station_radius)
        if station is None:
            response.message = "Not at a harvest station."
            return response
        if self.model.remaining[station.name] == 0:
            response.message = f"{station.name} is already harvested."
            return response

        self.current_row = station.name
        self.publish_status(f"HARVESTING {station.name}")
        response.success = True
        response.message = (
            f"Harvesting {station.name} ({self.model.remaining[station.name]} apples left)."
        )
        self.get_logger().info(response.message)
        return response

    def harvest_step(self):
        """Timer: one apple per tick while a row is being harvested."""
        if self.current_row is None:
            return
        row = self.current_row
        if self.model.pick_one(row):
            self.publish_crate()
            self.sound.play("pop")
        if self.model.remaining[row] == 0:
            self.finish(f"DONE {row} CRATE_FULL" if self.model.full else f"DONE {row}")
        elif self.model.full:
            self.finish(f"CRATE_FULL {row}")

    def finish(self, status):
        self.current_row = None
        self.publish_status(status)
        self.sound.play("chime")
        self.get_logger().info(
            f"{status}: crate {self.model.apples_in_crate} apples, {self.model.weight_kg:.1f} kg."
        )

    def unload_callback(self, request, response):
        response.success = False
        if self.current_row is not None:
            response.message = "Still harvesting."
            return response
        position = self.robot_position()
        if position is None:
            response.message = "Robot pose unknown (no map -> base_footprint TF)."
            return response
        distance = math.hypot(position[0] - self.delivery_x, position[1] - self.delivery_y)
        if distance > self.delivery_radius:
            response.message = f"Not at the delivery point ({distance:.1f} m away)."
            return response

        count = self.model.unload()
        self.publish_crate()
        self.sound.play("unload")
        self.publish_status("IDLE")
        response.success = True
        response.message = f"Unloaded {count} apples ({self.model.delivered} delivered in total)."
        self.get_logger().info(response.message)
        return response

    def publish_crate(self):
        self.weight_pub.publish(Float32(data=float(self.model.weight_kg)))
        self.full_pub.publish(Bool(data=self.model.full))

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = HarvestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
