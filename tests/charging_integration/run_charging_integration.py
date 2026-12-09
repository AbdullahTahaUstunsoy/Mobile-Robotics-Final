import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node("charging_integration_test")

nav = ActionClient(node, NavigateToPose, "/navigate_to_pose")
low_service = node.create_client(Trigger, "/battery/set_low")

battery = None
position = None
active_goal = None
active_result = None
last_status = None


def log(message):
    stamp = node.get_clock().now().nanoseconds / 1e9
    print(f"[{stamp:.1f} sim s] {message}", flush=True)


def battery_callback(msg):
    global battery, last_status
    battery = msg
    if msg.power_supply_status != last_status:
        log(f"Battery: {msg.percentage * 100:.2f}% | Status: {msg.power_supply_status}")
        last_status = msg.power_supply_status


def feedback_callback(msg):
    global position
    position = msg.feedback.current_pose.pose.position


node.create_subscription(BatteryState, "/battery_state", battery_callback, 10)


def wait_until(condition, timeout=300):
    start = time.monotonic()
    last_log = start
    while rclpy.ok():
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if now - start > timeout:
            raise RuntimeError("Test timeout")
        if now - last_log > 20:
            if battery is not None:
                log(f"Waiting... Battery: {battery.percentage * 100:.2f}%")
            last_log = now


def wait_future(future, timeout=300):
    wait_until(future.done, timeout)
    return future.result()


def send_goal(x, y, yaw):
    global active_goal, active_result, position

    position = None
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = float(x)
    goal.pose.pose.position.y = float(y)
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)

    log(f"Sending goal: ({x}, {y})")
    future = nav.send_goal_async(goal, feedback_callback=feedback_callback)
    active_goal = wait_future(future, 30)

    if not active_goal.accepted:
        raise RuntimeError("Navigation goal rejected")

    active_result = active_goal.get_result_async()
    return active_result


def check_success(result):
    response = wait_future(result, 400)
    if response.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"Navigation failed: status {response.status}")


try:
    if not nav.wait_for_server(timeout_sec=20):
        raise RuntimeError("Nav2 unavailable")

    if not low_service.wait_for_service(timeout_sec=20):
        raise RuntimeError("Battery service unavailable")

    wait_until(
        lambda: (
            battery is not None
            and battery.percentage >= 0.999
            and battery.power_supply_status == 4
        ),
        30,
    )

    log("TEST START: Battery fully charged")

    # Start mission towards Hall A.
    mission = send_goal(8.4, 0.3, math.pi / 2)

    # Wait until robot has moved away from the dock.
    wait_until(
        lambda: (
            mission.done() or (position is not None and math.hypot(position.x, position.y) >= 1.5)
        ),
        180,
    )

    if mission.done():
        raise RuntimeError("Mission ended before battery test")

    # Simulate low battery.
    response = wait_future(low_service.call_async(Trigger.Request()), 20)
    if not response.success:
        raise RuntimeError("Low battery service failed")

    wait_until(lambda: battery.percentage < 0.20 or mission.done(), 30)

    if mission.done():
        raise RuntimeError("Mission ended before cancellation")

    log(f"LOW BATTERY: {battery.percentage * 100:.2f}%")

    # Cancel current mission.
    response = wait_future(active_goal.cancel_goal_async(), 30)
    if not response.goals_canceling:
        raise RuntimeError("Cancellation rejected")

    result = wait_future(mission, 30)
    if result.status != GoalStatus.STATUS_CANCELED:
        raise RuntimeError("Mission was not cancelled")

    log("MISSION CANCELLED")

    # Return autonomously to charging station.
    log("RETURNING TO CHARGING STATION")
    dock = send_goal(0.0, 0.0, 0.0)
    check_success(dock)
    log("DOCK GOAL REACHED")

    wait_until(lambda: battery.power_supply_status in (1, 4), 60)
    log(f"CHARGING DETECTED: {battery.percentage * 100:.2f}%")

    wait_until(lambda: battery.percentage >= 0.999 and battery.power_supply_status == 4, 450)
    log("BATTERY FULLY CHARGED: 100%")

    # Resume original navigation goal.
    log("RESUMING ORIGINAL MISSION")
    resumed = send_goal(8.4, 0.3, math.pi / 2)
    check_success(resumed)

    log("ORIGINAL MISSION COMPLETED")
    log("INTEGRATION TEST PASSED")

except (Exception, KeyboardInterrupt) as error:
    log(f"TEST STOPPED: {error}")

finally:
    if active_goal is not None and active_result is not None:
        if not active_result.done() and rclpy.ok():
            try:
                wait_future(active_goal.cancel_goal_async(), 10)
                wait_future(active_result, 15)
            except Exception:
                print("Cancellation not confirmed. Stop Nav2.")

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
