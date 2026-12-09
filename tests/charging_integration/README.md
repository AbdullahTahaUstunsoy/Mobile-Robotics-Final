# Autonomous Charging Integration Test

## Objective

Verify that the virtual battery system works together
with AMCL, EKF and Nav2.

The test uses a standalone Python script without modifying
the existing navigation or mission management code.

## Test Scenario

1. Start with a fully charged battery.
2. Navigate towards Hall A (8.4, 0.3).
3. Simulate low battery after moving 1.5 meters.
4. Detect battery percentage below 20%.
5. Cancel the current navigation goal.
6. Navigate back to the charging station (0, 0).
7. Wait until the battery reaches 100%.
8. Resume the original navigation goal.
9. Verify successful arrival at Hall A.

## Running the Test

Build the workspace and source the ROS 2 environment.

Terminal 1:

    ros2 launch greenhouse_navigation navigation.launch.py headless:=true rviz:=false

Terminal 2:

    ros2 launch greenhouse_behavior battery.launch.py

Optional visualization:

    rviz2 -d src/greenhouse_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true

Set the RViz frame rate to 5 FPS on limited hardware.

After all navigation nodes are active and the robot is
fully charged at the dock, run:

    python3 tests/charging_integration/run_charging_integration.py --ros-args -p use_sim_time:=true

A successful test prints INTEGRATION TEST PASSED.
Check the output explicitly for this message.

## Experimental Results

| Metric | Attempt 2 | Attempt 3 |
|---|---:|---:|
| RViz | Disabled | 5 FPS |
| Low battery | 14.93% | 14.80% |
| Return to dock | 12.2 s | 12.3 s |
| Charging duration | 43.0 s | 43.0 s |
| Resumed navigation | 40.2 s | 40.4 s |
| Total duration | 102.2 s | 103.0 s |
| Result | Passed | Passed |

All durations are measured in simulation time.

## Known Issues and Limitations

The first attempt successfully returned to the dock and
completed charging. However, Nav2 became unavailable
before the original navigation goal could be resumed.

The logs showed lifecycle heartbeat and collision monitor
reconfiguration errors.

The second attempt passed with RViz disabled.
The third attempt passed with RViz limited to 5 FPS.

Reducing visualization load improved the observed results,
but the root cause of the lifecycle failure was not confirmed.

Low battery is simulated using the /battery/set_low service.
Charging is virtual and based on the estimated docking pose.
The test verifies navigation goal resumption, not the complete
harvesting mission manager.

## Evidence

The results directory contains all three experiment logs.

The screenshots directory contains RViz images from the
third attempt and the TF tree visualization.

## Contribution

Batuhan Akin - Localization, EKF sensor fusion,
virtual battery and charging integration testing.
