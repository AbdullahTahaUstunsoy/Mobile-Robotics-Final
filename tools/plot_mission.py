"""Plots and a table for the report from the CSV files of one mission run.

    python3 tools/plot_mission.py                    # newest run in ~/.ros/mission_logs
    python3 tools/plot_mission.py path/20261226_203649_track.csv
    python3 tools/plot_mission.py --out docs/images  # folder for the PNG files

Writes <run>_timeline.png (battery with the charging stops, apples picked and delivered) and
<run>_goals.png (duration of every Nav2 goal), and prints the goals as a Markdown table.
Needs matplotlib: sudo apt install python3-matplotlib
"""

import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

LOG_DIR = Path.home() / ".ros/mission_logs"
LOW_BATTERY = 20  # %, low_battery of the mission node
BLUE, ORANGE, INK, MUTED, GRID = "#2a78d6", "#eb6834", "#0b0b0b", "#52514e", "#e1e0d9"
SURFACE, CHARGING = "#fcfcfb", "#e8eef7"


def read(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def newest_track():
    # A run that was stopped at once has only a header
    tracks = [p for p in LOG_DIR.glob("*_track.csv") if len(read(p)) > 1]
    return max(tracks, default=None, key=lambda p: p.name)


def spans(track, state):
    """(start, end) of every stretch in the given state, in seconds."""
    found, start = [], None
    for row in track:
        time = float(row["time_s"])
        if row["state"] == state and start is None:
            start = time
        elif row["state"] != state and start is not None:
            found.append((start, time))
            start = None
    if start is not None:
        found.append((start, float(track[-1]["time_s"])))
    return found


def style(ax):
    ax.set_facecolor(SURFACE)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=MUTED, length=0)
    ax.set_axisbelow(True)


def plot_timeline(track, path):
    t0 = float(track[0]["time_s"])
    minutes = [(float(r["time_s"]) - t0) / 60 for r in track]
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(10, 6), sharex=True, facecolor=SURFACE)
    for ax in (top, bottom):
        style(ax)
        ax.grid(axis="y", color=GRID, linewidth=0.8)
    for start, end in spans(track, "CHARGING"):
        left, right = (start - t0) / 60, (end - t0) / 60
        top.axvspan(left, right, color=CHARGING, linewidth=0)
        top.text((left + right) / 2, 4, "charging", ha="center", color=MUTED, fontsize=9)
    top.plot(minutes, [100 * float(r["battery"]) for r in track], color=BLUE, linewidth=2)
    top.axhline(LOW_BATTERY, color=MUTED, linewidth=1, linestyle="--")
    top.text(0, LOW_BATTERY + 2, "return to the dock below 20 %", color=MUTED, fontsize=9)
    top.set_ylim(0, 105)
    top.set_title("Battery (%)", loc="left", color=INK, fontsize=11)

    for column, color, label in (
        ("delivered", BLUE, "delivered in total"),
        ("apples", ORANGE, "in the crate"),
    ):
        values = [int(r[column]) for r in track]
        bottom.step(minutes, values, where="post", color=color, linewidth=2, label=label)
    bottom.set_ylim(bottom=0)
    bottom.yaxis.get_major_locator().set_params(integer=True)
    bottom.set_title("Apples", loc="left", color=INK, fontsize=11)
    bottom.legend(loc="upper left", frameon=False, labelcolor=INK, fontsize=9)
    bottom.set_xlabel("Simulation time (min)", color=MUTED)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_goals(goals, path):
    fig, ax = plt.subplots(figsize=(10, 1.2 + 0.32 * len(goals)), facecolor=SURFACE)
    style(ax)
    durations = [float(g["duration_s"]) for g in goals]
    bars = ax.barh(range(len(goals)), durations, height=0.6, color=BLUE)
    labels = [
        f"{d:.0f} s" + ("" if g["result"] == "succeeded" else f", {g['result']}")
        for d, g in zip(durations, goals, strict=True)
    ]
    ax.bar_label(bars, labels, padding=4, color=INK, fontsize=9)
    ax.set_yticks(range(len(goals)), [f"{i}. {g['target']}" for i, g in enumerate(goals, 1)])
    ax.invert_yaxis()
    ax.set_xticks([])
    ax.spines["bottom"].set_visible(False)
    ax.margins(x=0.15)
    ax.set_title(
        "Duration of each Nav2 goal (canceled: stopped for an apple or a low battery)",
        loc="left",
        color=INK,
        fontsize=11,
    )
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def print_table(track, goals):
    print("| # | State | Target | Result | Time (s) | Distance (m) | Battery (%) |")
    print("|---:|---|---|---|---:|---:|---:|")
    for i, g in enumerate(goals, 1):
        battery = f"{100 * float(g['battery_start']):.0f} → {100 * float(g['battery_end']):.0f}"
        print(
            f"| {i} | {g['state']} | {g['target']} | {g['result']} | {g['duration_s']} "
            f"| {g['distance_m']} | {battery} |"
        )
    minutes = (float(track[-1]["time_s"]) - float(track[0]["time_s"])) / 60
    distance = sum(float(g["distance_m"]) for g in goals)
    print(
        f"\n{minutes:.1f} min, {distance:.0f} m, {track[-1]['delivered']} apples delivered, "
        f"{len(spans(track, 'CHARGING'))} charging stop(s), ended in {track[-1]['state']}"
    )


def main():
    parser = argparse.ArgumentParser(description="Plots for the report from one mission run")
    parser.add_argument("track", nargs="?", type=Path, help="<run>_track.csv (default: newest)")
    parser.add_argument("--out", type=Path, help="folder for the PNG files (default: next to it)")
    args = parser.parse_args()

    track_file = args.track or newest_track()
    if track_file is None:
        sys.exit(f"No mission run in {LOG_DIR}")
    run = track_file.name.removesuffix("_track.csv")
    track, goals = read(track_file), read(track_file.with_name(f"{run}_goals.csv"))
    if not track or not goals:
        sys.exit(f"{track_file} has no finished goal yet")
    out = args.out or track_file.parent
    out.mkdir(parents=True, exist_ok=True)
    plot_timeline(track, out / f"{run}_timeline.png")
    plot_goals(goals, out / f"{run}_goals.png")
    print_table(track, goals)
    print(f"Plots: {out}/{run}_timeline.png, {out}/{run}_goals.png")


if __name__ == "__main__":
    main()
