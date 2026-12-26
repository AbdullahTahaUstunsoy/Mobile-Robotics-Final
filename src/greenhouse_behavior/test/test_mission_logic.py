"""Tests of the mission state machine (no ROS)."""

import math

from greenhouse_behavior.mission_logic import (
    Cancel,
    Drive,
    Inputs,
    Lane,
    Mission,
    StartHarvest,
    State,
    StopHarvest,
    Unload,
)

NORTH = math.pi / 2
LANES = [Lane("a", 4.0, -1.0, 2.0, NORTH), Lane("b", 6.0, 2.0, -1.0, -NORTH)]
DELIVERY = (1.1, -8.0, math.pi)
DOCK = (0.0, 0.0, 0.0)


def make(lanes=LANES):
    return Mission(lanes, DELIVERY, DOCK)


def scanning(**inputs):
    """A mission that has reached the first lane and drives along it."""
    m = make()
    m.start(Inputs())
    assert m.step(Inputs(nav="succeeded")) == [Drive("a end", 4.0, 2.0, NORTH)]
    assert m.state == State.SCAN_LANE
    return m


def targets(commands):
    return [c.target for c in commands if isinstance(c, Drive)]


def test_tour_without_apples_visits_all_lanes_and_ends_at_the_dock():
    m = make()
    visited = targets(m.start(Inputs()))
    while m.active:
        visited += targets(m.step(Inputs(nav="succeeded")))
    assert visited == ["a", "a end", "b", "b end", "dock"]
    assert m.state == State.DONE


def test_waits_while_the_goal_is_running():
    m = make()
    m.start(Inputs())
    assert m.step(Inputs()) == []
    assert m.state == State.GO_TO_LANE


def test_stops_for_a_ripe_apple_and_drives_on():
    m = scanning()
    assert m.step(Inputs(position=(4.0, 0.0), ripe_in_view=1)) == [Cancel()]
    assert m.step(Inputs(position=(4.0, 0.1), ripe_in_view=1)) == []  # still stopping
    assert m.step(Inputs(position=(4.0, 0.1), nav="canceled")) == [StartHarvest()]
    assert m.step(Inputs(position=(4.0, 0.1), nav="canceled")) == []  # picking
    done = Inputs(position=(4.0, 0.1), nav="canceled", harvest="DONE", apples=1)
    assert targets(m.step(done)) == ["a end"]
    # Not again for the same place, but again farther on
    assert m.step(Inputs(position=(4.0, 0.2), ripe_in_view=1)) == []
    assert m.step(Inputs(position=(4.0, 0.5), ripe_in_view=1)) == [Cancel()]


def test_apples_in_view_at_the_lane_end_are_picked_once():
    m = scanning()
    end = {"position": (4.0, 2.0), "ripe_in_view": 1, "nav": "succeeded"}
    assert m.step(Inputs(**end)) == [StartHarvest()]
    assert targets(m.step(Inputs(**end, harvest="FAILED"))) == ["a end"]
    assert targets(m.step(Inputs(**end))) == ["b"]
    assert m.failed_picks == 1


def test_full_crate_is_delivered_and_the_lane_goes_on_where_it_stopped():
    m = scanning()
    here = (4.0, 0.7)
    m.step(Inputs(position=here, ripe_in_view=2))
    m.step(Inputs(position=here, nav="canceled"))
    assert targets(m.step(Inputs(position=here, harvest="CRATE_FULL", apples=5))) == ["delivery"]
    assert m.step(Inputs(nav="succeeded", apples=5)) == [Unload()]
    assert m.step(Inputs(unload=True, apples=5, crate_full=True)) == []  # old count
    # The weight topic still says full for a moment: not a reason to deliver again
    assert m.step(Inputs(unload=True, apples=0, crate_full=True)) == [Drive("a", 4.0, 0.7, NORTH)]
    assert targets(m.step(Inputs(nav="succeeded"))) == ["a end"]


def test_rest_of_the_crate_is_delivered_at_the_end():
    m = make(LANES[:1])
    m.start(Inputs())
    m.step(Inputs(nav="succeeded", apples=2))
    assert targets(m.step(Inputs(nav="succeeded", apples=2))) == ["delivery"]
    m.step(Inputs(nav="succeeded", apples=2))
    assert targets(m.step(Inputs(unload=True, apples=0))) == ["dock"]
    m.step(Inputs(nav="succeeded"))
    assert m.state == State.DONE


def test_low_battery_interrupts_the_lane_and_resumes_after_charging():
    m = scanning()
    assert targets(m.step(Inputs(position=(4.0, 0.4), battery=0.15))) == ["dock"]
    m.step(Inputs(nav="succeeded", battery=0.14))
    assert m.state == State.CHARGING
    assert m.step(Inputs(battery=0.6, charging=True)) == []
    assert m.step(Inputs(battery=1.0, charging=True)) == [Drive("a", 4.0, 0.4, NORTH)]


def test_low_battery_while_picking_stops_the_harvest():
    m = scanning()
    m.step(Inputs(ripe_in_view=1))
    m.step(Inputs(nav="canceled"))
    commands = m.step(Inputs(battery=0.1))
    assert commands[0] == StopHarvest()
    assert targets(commands) == ["dock"]


def test_battery_comes_before_a_full_crate_and_delivery_follows():
    m = scanning()
    m.step(Inputs(ripe_in_view=1))
    m.step(Inputs(nav="canceled"))
    assert targets(m.step(Inputs(harvest="CRATE_FULL", apples=5, battery=0.1))) == ["dock"]
    m.step(Inputs(nav="succeeded", battery=0.1, apples=5))
    assert targets(m.step(Inputs(battery=1.0, charging=True, apples=5))) == ["delivery"]


def test_dock_is_approached_again_if_it_does_not_charge():
    m = scanning()
    m.step(Inputs(battery=0.1))
    m.step(Inputs(now=1.0, battery=0.1, nav="succeeded"))
    assert m.step(Inputs(now=5.0, battery=0.1)) == []
    assert targets(m.step(Inputs(now=12.0, battery=0.1))) == ["dock"]
    for start in (20.0, 40.0):
        m.step(Inputs(now=start, battery=0.1, nav="succeeded"))
        m.step(Inputs(now=start + 15.0, battery=0.1))
    assert m.state == State.FAILED


def test_failed_goal_is_retried_then_the_lane_is_skipped():
    m = make()
    m.start(Inputs())
    sent, now = [], 0.0
    while m.lane_index == 0:
        now += 1.0
        commands = m.step(Inputs(now=now, nav=None if sent == [] and now < 2 else "failed"))
        sent += targets(commands)
    assert sent == ["a", "a", "b"]
    assert m.skipped_lanes == ["a"]


def test_gives_up_when_the_delivery_point_cannot_be_reached():
    m = make([])
    assert targets(m.start(Inputs(apples=3))) == ["delivery"]
    for now in range(30):
        m.step(Inputs(now=float(now), nav="failed", apples=3))
    assert m.state == State.FAILED
    assert "GO_TO_DELIVERY" in m.error


def test_harvest_timeout_counts_as_failed():
    m = scanning()
    m.step(Inputs(ripe_in_view=1))
    m.step(Inputs(nav="canceled"))
    commands = m.step(Inputs(now=100.0))
    assert commands[0] == StopHarvest()
    assert targets(commands) == ["a end"]
    assert m.failed_picks == 1


def test_stop_and_start_go_on_in_the_same_lane():
    m = scanning()
    assert m.stop(Inputs(position=(4.0, 1.2))) == [Cancel()]
    assert m.state == State.IDLE
    assert m.step(Inputs(battery=0.1)) == []  # idle: no driving on its own
    assert m.start(Inputs()) == [Drive("a", 4.0, 1.2, NORTH)]


def test_go_to_charges_first_if_needed_then_ends_idle():
    m = make()
    assert targets(m.go_to("hall_b", (6.2, -8.3, 0.0), Inputs())) == ["hall_b"]
    assert targets(m.step(Inputs(battery=0.1))) == ["dock"]
    m.step(Inputs(battery=0.1, nav="succeeded"))
    assert targets(m.step(Inputs(battery=1.0, charging=True))) == ["hall_b"]
    m.step(Inputs(nav="succeeded"))
    assert m.state == State.IDLE


def test_return_to_dock_stays_there_and_the_tour_can_go_on():
    m = scanning()
    assert targets(m.return_to_dock(Inputs(position=(4.0, 0.9)))) == ["dock"]
    m.step(Inputs(nav="succeeded"))
    assert m.state == State.IDLE
    assert m.start(Inputs()) == [Drive("a", 4.0, 0.9, NORTH)]
