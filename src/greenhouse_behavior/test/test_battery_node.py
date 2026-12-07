"""Unit tests for virtual battery behavior."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from greenhouse_behavior.battery_node import BatteryNode


def make_battery(level=1.0, distance=0.0, docked=False):
    return SimpleNamespace(
        level=level,
        low_threshold=0.20,
        drain_per_meter=0.005,
        drain_per_second=0.0005,
        charge_rate=0.02,
        pending_distance=distance,
        last_time=Time(seconds=10),
        low_warning=False,
        charging=False,
        get_clock=lambda: SimpleNamespace(
            now=lambda: Time(seconds=20)
        ),
        get_logger=lambda: Mock(),
        publisher=Mock(),
        is_docked=lambda now: docked,
    )


def test_initial_clock():
    node = make_battery()
    node.last_time = None
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(1.0)


def test_idle_consumption():
    node = make_battery()
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(0.995)


def test_distance_consumption():
    node = make_battery(distance=2.0)
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(0.985)


def test_manual_low_battery():
    node = make_battery()
    response = BatteryNode.set_low_callback(
        node, Trigger.Request(), Trigger.Response()
    )
    assert response.success
    assert node.level == pytest.approx(0.15)


def test_low_battery_warning():
    node = make_battery(level=0.15)
    BatteryNode.update_battery(node)
    assert node.low_warning is True


def test_charging():
    node = make_battery(level=0.50, docked=True)
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(0.70)
    msg = node.publisher.publish.call_args.args[0]
    assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING


def test_full_charge_limit():
    node = make_battery(level=0.95, docked=True)
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(1.0)
    msg = node.publisher.publish.call_args.args[0]
    assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_FULL


def test_empty_battery_limit():
    node = make_battery(level=0.001)
    BatteryNode.update_battery(node)
    assert node.level == pytest.approx(0.0)


def test_leaving_charging_station():
    node = make_battery()
    node.charging = True
    BatteryNode.update_battery(node)
    assert node.charging is False
    assert node.level < 1.0
    msg = node.publisher.publish.call_args.args[0]
    assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
