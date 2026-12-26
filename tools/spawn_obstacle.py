"""Put a harvest crate that is not in the saved map into the corridor, or take it away again.

    python3 tools/spawn_obstacle.py                  # in the corridor, on the way to hall A
    python3 tools/spawn_obstacle.py --at 9.3 0.0     # somewhere else (world frame, m)
    python3 tools/spawn_obstacle.py --remove

World frame = map frame + (0.9, 4.0). The crate is 0.5 x 0.5 x 0.6 m, so the lidar (0.23 m above
the ground) sees it. The corridor is 2 m wide: a crate in the middle leaves 0.75 m on each side.
"""

import argparse
import os
import subprocess
import sys

WORLD = "greenhouse_complex"
NAME = "new_obstacle"
SIZE = "0.5 0.5 0.6"
SDF = (
    f"<sdf version='1.9'><model name='{NAME}'><static>true</static><link name='link'>"
    f"<collision name='c'><geometry><box><size>{SIZE}</size></box></geometry></collision>"
    f"<visual name='v'><geometry><box><size>{SIZE}</size></box></geometry><material>"
    "<ambient>0.9 0.45 0.1 1</ambient><diffuse>0.9 0.45 0.1 1</diffuse>"
    "</material></visual></link></model></sdf>"
)


def call(service, request_type, request):
    """Call a Gazebo service of the world; True if it answered with success."""
    # sim.launch.py sets the same GZ_IP, otherwise a VPN can hide the simulation
    env = dict(os.environ, GZ_IP=os.environ.get("GZ_IP", "127.0.0.1"))
    command = ["gz", "service", "-s", f"/world/{WORLD}/{service}", "--reqtype", request_type]
    command += ["--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request]
    result = subprocess.run(command, capture_output=True, text=True, env=env)
    return "data: true" in result.stdout


def main():
    parser = argparse.ArgumentParser(
        description="Add or remove an obstacle that is not in the map"
    )
    parser.add_argument("--at", nargs=2, type=float, default=(5.5, 0.0), metavar=("X", "Y"))
    parser.add_argument("--remove", action="store_true")
    args = parser.parse_args()
    if args.remove:
        ok = call("remove", "gz.msgs.Entity", f'name: "{NAME}" type: MODEL')
    else:
        x, y = args.at
        pose = f"position: {{x: {x}, y: {y}, z: 0.3}}"
        ok = call("create", "gz.msgs.EntityFactory", f'sdf: "{SDF}" pose: {{{pose}}}')
    if not ok:
        sys.exit("Gazebo did not answer: is the simulation running?")
    print("Obstacle removed" if args.remove else f"Obstacle at world ({x}, {y})")


if __name__ == "__main__":
    main()
