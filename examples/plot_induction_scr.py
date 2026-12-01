#!/usr/bin/env python3
"""Plot the SCR torque-speed sweep, cutting trials, and commutation close-up."""

import argparse
from collections import defaultdict
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

STEPS_PER_CYCLE = 480
ZOOM_START = 28*STEPS_PER_CYCLE
ZOOM_END = ZOOM_START + 3*STEPS_PER_CYCLE
ZOOM_ANGLE = 60
STYLES = {0: "-", 30: "--", 60: "-", 90: "-", 120: "-"}


def plot_curves(path):
    curves = defaultdict(list)
    with path.open(newline="") as file:
        for row in csv.DictReader(file):
            curves[int(row["firing_deg"])].append({key: float(value) for key, value in row.items()})
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    for angle, rows in curves.items():
        speeds = [row["shaft_rpm"] for row in rows]
        for axis, key in zip(axes, ("mean_torque_nm", "line_rms_a", "true_pf")):
            axis.plot(speeds, [row[key] for row in rows], lw=1.6, ls=STYLES[angle], label=f"{angle}°")
    for axis in axes:
        axis.axvline(3600, ls=":", color="0.55")
    axes[0].axhline(0, ls=":", color="0.55")
    axes[0].set(title="SCR firing delay at held shaft speed", ylabel="Mean motor torque (Nm)")
    axes[0].legend(title="Firing delay", ncols=5, loc="upper left")
    axes[1].set_ylabel("Line current RMS (A)")
    axes[2].set(xlabel="Shaft speed (rpm); vertical marker is synchronous speed",
                ylabel="True power factor")
    return fig


def read_cut(path):
    speed = defaultdict(list)
    current = defaultdict(list)
    zoom = []
    with path.open(newline="") as file:
        last_angle = None
        for row in csv.DictReader(file):
            angle = int(row["firing_deg"])
            if angle != last_angle:
                last_angle, sample, sum_i2 = angle, 0, 0.0
            time = float(row["time_s"])
            if sample % 24 == 0:
                speed[angle].append((time, float(row["shaft_rpm"])))
            if sample > 0:
                sum_i2 += float(row["line_a"])**2
                if sample % STEPS_PER_CYCLE == 0:
                    current[angle].append((time, math.sqrt(sum_i2/STEPS_PER_CYCLE)))
                    sum_i2 = 0.0
            if angle == ZOOM_ANGLE and ZOOM_START <= sample <= ZOOM_END:
                zoom.append({key: float(value) for key, value in row.items()})
            sample += 1
    return speed, current, zoom


def plot_cut(speed, current):
    fig, (rpm, amps) = plt.subplots(2, 1, sharex=True, figsize=(9, 5.5))
    for axis, traces in [(rpm, speed), (amps, current)]:
        for angle, points in traces.items():
            axis.plot(*zip(*points), ls=STYLES[angle], label=f"{angle}°")
        axis.set_xlim(0, 3)
    rpm.set(title="Three seconds of cutting with the same two-flute load", ylabel="Shaft speed (rpm)")
    rpm.legend(title="Firing delay", loc="center left", bbox_to_anchor=(1.02, .5))
    amps.set(xlabel="Time since applying load and firing delay (s)", ylabel="Line current RMS (A)")
    return fig


def plot_commutation(rows):
    fig, (torque, current, gates) = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    times = [1000*row["time_s"] for row in rows]

    def trace(axis, key, label, **kwargs):
        axis.plot(times, [row[key] for row in rows], label=label, **kwargs)

    trace(torque, "motor_nm", "motor")
    trace(torque, "tooth_nm", "tooth load")
    torque.axhline(0, color="0.6", ls=":")
    torque.set(title=f"{ZOOM_ANGLE}° firing delay during the cut", ylabel="Torque (Nm)")
    torque.legend(loc="center left", bbox_to_anchor=(1.02, .5))
    trace(current, "line_a", "line current")
    current.set_ylabel("Line current (A)")
    mains = current.twinx()
    mains.set_label("mains")
    trace(mains, "mains_v", "mains voltage", color="0.55", lw=1)
    mains.set_ylabel("60 Hz mains (V)", color="0.45")
    mains.tick_params(axis="y", colors="0.45")
    for key, offset, color in (("gate", 0, "C3"), ("scr", 3, "C2")):
        gates.step(times, [offset + row[key] for row in rows], where="post", color=color)
    gates.set(yticks=[-1, 0, 1, 2, 3, 4], yticklabels=["−", "Gate off", "+", "−", "SCR off", "+"],
              ylim=(-1.4, 4.4), xlabel="Time since applying load and firing delay (ms)",
              xlim=(times[0], times[-1]))
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("curves_csv", type=Path)
    parser.add_argument("cut_csv", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    speed, current, zoom = read_cut(args.cut_csv)
    for name, fig in [("curves", plot_curves(args.curves_csv)), ("cut", plot_cut(speed, current)),
                      ("commutation", plot_commutation(zoom))]:
        for axis in fig.axes:
            if axis.get_label() != "mains":
                axis.grid(alpha=.25)
        fig.tight_layout()
        fig.savefig(args.output_dir / f"induction_scr_{name}.png", dpi=150)
        plt.close(fig)


if __name__ == "__main__":
    main()
