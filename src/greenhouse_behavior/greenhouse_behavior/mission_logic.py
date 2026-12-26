"""Mission state machine of the greenhouse robot, without ROS (see mission_node.py).

The node calls `Mission.step(inputs)` a few times per second and carries out the returned
commands. The robot drives along the harvest lanes, stops for ripe apples, delivers the crate
when it is full and goes to the charging dock when the battery is low, then goes on where it
stopped. Priority: battery > full crate > harvest.

    GO_TO_LANE -> SCAN_LANE -> STOPPING -> HARVEST -> SCAN_LANE ... -> next lane
    crate full, or no lanes left:  GO_TO_DELIVERY -> UNLOAD
    battery low, or all done:      GO_TO_DOCK -> CHARGING (or DONE)
"""

import math
from dataclasses import dataclass
from enum import Enum


class State(Enum):
    IDLE = "IDLE"
    GO_TO_LANE = "GO_TO_LANE"  # to the start of a lane, or back to where the robot left it
    SCAN_LANE = "SCAN_LANE"  # driving along the lane, watching for ripe apples
    STOPPING = "STOPPING"  # ripe apple seen: waiting until Nav2 has stopped the robot
    HARVEST = "HARVEST"  # the harvest node picks the apples in view
    GO_TO_DELIVERY = "GO_TO_DELIVERY"
    UNLOAD = "UNLOAD"
    GO_TO_DOCK = "GO_TO_DOCK"
    CHARGING = "CHARGING"
    GO_TO = "GO_TO"  # single goal from the user
    DONE = "DONE"  # all lanes harvested and delivered, robot at the dock
    FAILED = "FAILED"  # gave up, see Mission.error


INACTIVE = (State.IDLE, State.DONE, State.FAILED)
# A low battery does not interrupt these: already on the way to the dock, or done in a moment
NOT_INTERRUPTED = (State.GO_TO_DOCK, State.CHARGING, State.UNLOAD)


@dataclass(frozen=True)
class Lane:
    name: str
    x: float
    start_y: float
    end_y: float
    yaw: float


# --- commands for the node -------------------------------------------------------------


@dataclass(frozen=True)
class Drive:
    """Send a Nav2 goal (map frame); it replaces the active one."""

    target: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Cancel:
    """Cancel the active Nav2 goal."""


@dataclass(frozen=True)
class StartHarvest:
    pass


@dataclass(frozen=True)
class StopHarvest:
    pass


@dataclass(frozen=True)
class Unload:
    pass


@dataclass
class Inputs:
    """What the node knows at one step."""

    now: float = 0.0  # s
    position: tuple = (0.0, 0.0)  # robot in the map frame
    battery: float = 1.0  # 0..1
    charging: bool = False  # charging or full, so on the dock
    ripe_in_view: int = 0
    apples: int = 0  # in the crate
    crate_full: bool = False  # from the weight sensor
    # Results of the last command of that kind, None while it is still running
    nav: str | None = None  # "succeeded", "failed" or "canceled"
    harvest: str | None = None  # "DONE", "CRATE_FULL" or "FAILED"
    unload: bool | None = None


class Mission:
    MAX_ATTEMPTS = 3  # per goal
    RETRY_DELAY = 3.0  # s between attempts
    MIN_MOVE = 0.3  # m to drive after a stop before stopping for apples again
    HARVEST_TIMEOUT = 60.0  # s
    DOCK_TIMEOUT = 10.0  # s at the dock without charging before driving there again

    def __init__(self, lanes, delivery, dock, capacity=5, low_battery=0.2, full_battery=0.99):
        self.lanes = list(lanes)
        self.delivery = delivery  # (x, y, yaw)
        self.dock = dock
        self.capacity = capacity
        self.low_battery = low_battery
        self.full_battery = full_battery
        self.state = State.IDLE
        self.error = ""
        self.user_target = None  # (name, x, y, yaw) of GO_TO
        self.reset()

    def reset(self):
        """Forget the progress: the next start begins with the first lane."""
        self.lane_index = 0
        self.resume_y = None  # where the robot left the current lane
        self.end_checked = False  # already picked at the end of the current lane
        self.last_stop = None
        self.failed_picks = 0
        self.skipped_lanes = []
        self.stop_at_dock = False  # user asked for the dock: do not go on afterwards
        self.attempts = 0
        self.retry_at = None
        self.state_since = 0.0

    # --- user commands ----------------------------------------------------------------

    @property
    def active(self):
        return self.state not in INACTIVE

    @property
    def lane(self):
        return self.lanes[self.lane_index] if self.lane_index < len(self.lanes) else None

    def start(self, inputs):
        """Start, or go on after stop(). After DONE the tour starts again."""
        if self.active:
            return []
        if self.state == State.DONE:
            self.reset()
        self.user_target = None
        self.stop_at_dock = False
        self.error = ""
        return self.next_task(inputs)

    def stop(self, inputs):
        if not self.active:
            return []
        commands = self.interrupt(inputs)
        self.user_target = None
        self.enter(State.IDLE, inputs)
        return [*commands, Cancel()]

    def go_to(self, name, pose, inputs):
        commands = self.interrupt(inputs)
        self.stop_at_dock = False
        self.error = ""
        self.user_target = (name, *pose)
        return commands + self.next_task(inputs)

    def return_to_dock(self, inputs):
        commands = self.interrupt(inputs)
        self.user_target = None
        self.error = ""
        self.stop_at_dock = True
        return commands + self.drive(State.GO_TO_DOCK, inputs)

    # --- the state machine ------------------------------------------------------------

    def step(self, inputs):
        """One step; returns the commands to carry out."""
        if not self.active:
            return []
        if inputs.battery < self.low_battery and self.state not in NOT_INTERRUPTED:
            return self.interrupt(inputs) + self.drive(State.GO_TO_DOCK, inputs)
        return getattr(self, "on_" + self.state.name.lower())(inputs)

    def next_task(self, inputs):
        """What to do now, by priority."""
        if inputs.battery < self.low_battery:
            return self.drive(State.GO_TO_DOCK, inputs)
        if self.user_target is not None:
            return self.drive(State.GO_TO, inputs)
        if self.crate_is_full(inputs):
            return self.drive(State.GO_TO_DELIVERY, inputs)
        if self.lane is not None:
            return self.drive(State.GO_TO_LANE, inputs)
        if inputs.apples > 0:
            return self.drive(State.GO_TO_DELIVERY, inputs)
        return self.drive(State.GO_TO_DOCK, inputs)

    def on_go_to_lane(self, inputs):
        if inputs.nav == "succeeded":
            self.last_stop = None  # stop again for the apples still in view
            return self.drive(State.SCAN_LANE, inputs)
        return self.retry(inputs, self.skip_lane)

    def on_scan_lane(self, inputs):
        if inputs.nav == "succeeded":
            if inputs.ripe_in_view > 0 and not self.end_checked:
                self.end_checked = True
                return self.harvest(inputs)
            return self.finish_lane(inputs)
        if inputs.nav is None and inputs.ripe_in_view > 0 and self.moved(inputs):
            self.enter(State.STOPPING, inputs)
            return [Cancel()]
        return self.retry(inputs, self.skip_lane)

    def on_stopping(self, inputs):
        return [] if inputs.nav is None else self.harvest(inputs)

    def on_harvest(self, inputs):
        commands = []
        result = inputs.harvest
        if result is None:
            if inputs.now - self.state_since < self.HARVEST_TIMEOUT:
                return []
            result, commands = "FAILED", [StopHarvest()]
        if result == "FAILED":
            self.failed_picks += 1
        self.resume_y = inputs.position[1]
        if result == "CRATE_FULL" or self.crate_is_full(inputs):
            return commands + self.drive(State.GO_TO_DELIVERY, inputs)
        return commands + self.drive(State.SCAN_LANE, inputs)

    def on_go_to_delivery(self, inputs):
        if inputs.nav == "succeeded":
            return self.unload(inputs)
        return self.retry(inputs, self.give_up)

    def on_unload(self, inputs):
        if inputs.unload is None:
            return []
        if inputs.unload:
            # The count arrives on another topic, possibly a moment later
            return self.next_task(inputs) if inputs.apples == 0 else []
        if self.attempts >= self.MAX_ATTEMPTS:
            return self.give_up(inputs)
        if inputs.now - self.state_since < self.RETRY_DELAY:
            return []
        return self.unload(inputs)

    def on_go_to_dock(self, inputs):
        if inputs.nav == "succeeded":
            if inputs.battery >= self.low_battery and self.stop_at_dock:
                self.enter(State.IDLE, inputs)
            elif inputs.battery >= self.low_battery and self.finished(inputs):
                self.enter(State.DONE, inputs)
            else:
                self.enter(State.CHARGING, inputs)
            return []
        return self.retry(inputs, self.give_up)

    def on_charging(self, inputs):
        if inputs.battery >= self.full_battery:
            self.attempts = 0
            if self.stop_at_dock:
                self.enter(State.IDLE, inputs)
                return []
            if self.finished(inputs):
                self.enter(State.DONE, inputs)
                return []
            return self.next_task(inputs)
        if inputs.charging:
            self.state_since = inputs.now
        elif inputs.now - self.state_since > self.DOCK_TIMEOUT:
            return self.try_again(inputs, State.GO_TO_DOCK, self.give_up)
        return []

    def on_go_to(self, inputs):
        if inputs.nav == "succeeded":
            self.user_target = None
            self.enter(State.IDLE, inputs)
            return []
        return self.retry(inputs, self.give_up)

    # --- helpers ----------------------------------------------------------------------

    def enter(self, state, inputs):
        self.state = state
        self.state_since = inputs.now
        self.retry_at = None

    def goal(self, state):
        """Nav2 goal of a driving state."""
        if state == State.GO_TO_LANE:
            y = self.lane.start_y if self.resume_y is None else self.resume_y
            return Drive(self.lane.name, self.lane.x, y, self.lane.yaw)
        if state == State.SCAN_LANE:
            return Drive(f"{self.lane.name} end", self.lane.x, self.lane.end_y, self.lane.yaw)
        if state == State.GO_TO_DELIVERY:
            return Drive("delivery", *self.delivery)
        if state == State.GO_TO_DOCK:
            return Drive("dock", *self.dock)
        return Drive(*self.user_target)

    def drive(self, state, inputs):
        """Enter a driving state with a fresh attempt counter."""
        self.attempts = 1
        self.enter(state, inputs)
        return [self.goal(state)]

    def retry(self, inputs, otherwise):
        """The goal is still running, or it failed: send it again a few times."""
        if inputs.nav is None:
            return []
        if self.retry_at is None:
            self.retry_at = inputs.now + self.RETRY_DELAY
        if inputs.now < self.retry_at:
            return []
        return self.try_again(inputs, self.state, otherwise)

    def try_again(self, inputs, state, otherwise):
        if self.attempts >= self.MAX_ATTEMPTS:
            return otherwise(inputs)
        self.attempts += 1
        self.enter(state, inputs)
        return [self.goal(state)]

    def harvest(self, inputs):
        self.last_stop = inputs.position
        self.enter(State.HARVEST, inputs)
        return [StartHarvest()]

    def unload(self, inputs):
        self.attempts = self.attempts + 1 if self.state == State.UNLOAD else 1
        self.enter(State.UNLOAD, inputs)
        return [Unload()]

    def finish_lane(self, inputs):
        self.lane_index += 1
        self.resume_y = None
        self.end_checked = False
        return self.next_task(inputs)

    def skip_lane(self, inputs):
        self.skipped_lanes.append(self.lane.name)
        return self.finish_lane(inputs)

    def give_up(self, inputs):
        self.error = f"{self.state.value} failed {self.attempts} times"
        self.enter(State.FAILED, inputs)
        return []

    def interrupt(self, inputs):
        """Remember where to go on in the lane; stop picking if the robot is picking."""
        if self.state in (State.SCAN_LANE, State.STOPPING, State.HARVEST):
            self.resume_y = inputs.position[1]
        return [StopHarvest()] if self.state == State.HARVEST else []

    def crate_is_full(self, inputs):
        # The weight is a 1 s median: right after unloading it still says full
        return inputs.apples >= self.capacity or (inputs.crate_full and inputs.apples > 0)

    def finished(self, inputs):
        return self.lane is None and inputs.apples == 0 and self.user_target is None

    def moved(self, inputs):
        return (
            self.last_stop is None or math.dist(inputs.position, self.last_stop) >= self.MIN_MOVE
        )
