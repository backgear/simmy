#!/usr/bin/env python3
"""Plot the single-phase induction example's CSV output (requires Matplotlib)."""

import argparse
import csv
from itertools import accumulate
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def read_traces(path):
    traces = {}
    with path.open(newline="") as file:
        for i, row in enumerate(csv.DictReader(file)):
            points, switches = traces.setdefault(row["case"], ([], []))
            closed = int(row["aux_closed"])
            time = float(row["time_s"])
            changed = not switches or switches[-1][1] != closed
            if changed:
                switches.append((time, closed))
            if i % 12 == 0 or changed:  # preserve every switch event
                points.append({key: float(value) for key, value in row.items() if key != "case"})
    return traces


def plot_trace(axis, rows, key, label, *, magnitude=False, **kwargs):
    axis.plot([row["time_s"] for row in rows],
              [abs(row[key]) if magnitude else row[key] for row in rows],
              label=label, **kwargs)


def plot_startup(traces):
    fig, ((speed, torque), (current, stalled)) = plt.subplots(2, 2, figsize=(11, 7))
    run, events = traces["capacitor start"]
    cutout = events[1][0]
    zoom = [row for row in run if abs(row["time_s"] - cutout) < .045]
    for name, (rows, _) in traces.items():
        plot_trace(speed, rows, "shaft_rpm", name, magnitude=True)
    plot_trace(torque, zoom, "torque_nm", "motor torque")
    for key, label in [("main_a", "main"), ("aux_a", "auxiliary"), ("line_a", "line")]:
        plot_trace(current, zoom, key, label)
    plot_trace(stalled, [row for row in traces["main only"][0] if row["time_s"] < .085],
               "line_a", "line (main only)")
    for axis in (speed, torque, current):
        axis.axvline(cutout, color="0.3", ls=":", label="cutout")
    speed.set(title="Starting from rest", ylabel="Speed magnitude (rpm)")
    torque.set(title="Torque at cutout", ylabel="Motor torque (Nm)")
    current.set(title="Currents at cutout", ylabel="Current (A)")
    stalled.set(title="Main only: current without motion", ylabel="Current (A)")
    for axis in (speed, torque, current, stalled):
        axis.set_xlabel("Time (s)")
        axis.legend(loc="best")
    return fig


def plot_switch_sweep(traces, mode, path):
    load_start = 1.8
    if mode == "load":
        fig = plt.figure(figsize=(10, 11))
        grid = fig.add_gridspec(5, 1, height_ratios=[1, 1, 1, 1.2, .55])
        speed = fig.add_subplot(grid[0])
        net = fig.add_subplot(grid[1], sharex=speed)
        switch = fig.add_subplot(grid[2], sharex=speed)
        current = fig.add_subplot(grid[3])
        charge = fig.add_subplot(grid[4], sharex=current)
        plot_reclose_current(traces, current, charge, path)
    else:
        fig, (speed, switch) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    for lane, (name, (rows, events)) in enumerate(traces.items()):
        plot_trace(speed, rows, "shaft_rpm", name, magnitude=True)
        if mode == "load":
            visible = [row for row in rows if row["time_s"] >= load_start]
            plot_trace(net, visible, "net_torque_cycle_nm", name)
        times, states = zip(*events, (rows[-1]["time_s"], events[-1][1]))
        switch.step(times, [lane + .5*state for state in states], where="post")
        if mode == "threshold" and len(events) > 1:
            event_row = next(row for row in rows if row["time_s"] == events[1][0])
            speed.plot(events[1][0], abs(event_row["shaft_rpm"]), "ko", ms=4)
    speed.set(ylabel="Speed magnitude (rpm)")
    switch.set(xlabel="Time (s)", title="Auxiliary branch (high = closed)",
               yticks=range(len(traces)), yticklabels=list(traces))
    if mode == "load":
        speed.set_title("Sustained brake applied at 2 s; 75% cutout / 65% reclose")
        for rpm in (1170, 1350):
            speed.axhline(rpm, color="0.65", ls=":")
        net.set(ylabel="Net shaft torque (Nm)", title="One-cycle average; positive accelerates")
        net.axhline(0, color="0.45", ls=":")
        speed.set_xlim(load_start, 5)
        for axis in (speed, net, switch):
            axis.axvline(2, color="0.65", ls=":")
        for axis in (speed, net):
            axis.tick_params(labelbottom=False)
    else:
        speed.set_title("Initial cutout speed (% of synchronous); dots mark opening")
    speed.legend(loc="best")
    return fig


def plot_reclose_current(traces, axis, charge, path):
    rows, events = traces["3 Nm"]
    reclose = next(time for time, closed in events if closed and time > 2)
    left, right = reclose - .045, reclose + .045
    zoom = [row for row in rows if left <= row["time_s"] <= right]
    period = 1/60
    # Include a full cycle of history before the close-up. Use the full-rate
    # samples for RMS, not the decimated trace.
    samples = []
    with path.open(newline="") as file:
        for row in csv.DictReader(file):
            if row["case"] != "3 Nm":
                continue
            time = float(row["time_s"])
            if time > right:
                break
            if time >= left - period:
                samples.append((time, float(row["line_a"]), float(row["aux_a"])))
    cycle = round(period/(samples[1][0] - samples[0][0]))
    indices = [i for i, (time, _, _) in enumerate(samples) if time >= left and i+1 >= cycle]
    for col, key, label, color in [(1, "line_a", "line", "C0"), (2, "aux_a", "auxiliary", "C1")]:
        plot_trace(axis, zoom, key, label, color=color)
        squares = list(accumulate((sample[col]**2 for sample in samples), initial=0.0))
        rms = [math.sqrt((squares[i+1] - squares[i+1-cycle])/cycle) for i in indices]
        axis.plot([samples[i][0] for i in indices], rms, color=color, ls="--", label=f"{label} RMS")
    axis.axvline(reclose, color="0.3", ls=":", label="reclose")
    axis.set(title="Current around first reclose (3 Nm); dashed = trailing one-cycle RMS",
             ylabel="Current (A)")
    axis.tick_params(labelbottom=False)
    axis.legend(loc="center left", bbox_to_anchor=(1.02, .5), borderaxespad=0).set_in_layout(False)
    plot_trace(charge, zoom, "cap_charge_mc", "capacitor charge", color="C4")
    charge.axvline(reclose, color="0.3", ls=":")
    charge.axhline(0, color="0.6", ls=":")
    charge.set(xlabel="Time (s)", ylabel="Cap charge (mC)")
    mains = charge.twinx()
    mains.set_label("mains")
    plot_trace(mains, zoom, "mains_v", "mains voltage", color="0.55", lw=1)
    mains.set_ylabel("60 Hz mains (V)", color="0.45")
    mains.tick_params(axis="y", colors="0.45")
    mains.set_yticks([-150, 0, 150])
    mains.set_ylim(-190, 190)


def plot_capacitor(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    fig, (phase, torque, current) = plt.subplots(3, 1, sharex=True, figsize=(8, 8))
    cap = [float(row["cap_uf"]) for row in rows]
    phase.plot(cap, [float(row["aux_lead_deg"]) for row in rows], "o-")
    torque.plot(cap, [abs(float(row["mean_torque_nm"])) for row in rows], "o-")
    for key, label in [("main_rms_a", "main"), ("aux_rms_a", "auxiliary"), ("line_rms_a", "line")]:
        current.plot(cap, [float(row[key]) for row in rows], "o-", label=label)
    phase.set(title="Locked rotor, switch held closed", ylabel="Aux lead over main (°)")
    torque.set_ylabel("Mean torque magnitude (Nm)")
    current.set(xlabel="Start capacitance (µF)", ylabel="RMS current (A)")
    current.legend()
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["startup", "threshold", "load", "capacitor"])
    parser.add_argument("csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.mode == "capacitor":
        fig = plot_capacitor(args.csv)
    else:
        traces = read_traces(args.csv)
        fig = (plot_startup(traces) if args.mode == "startup"
               else plot_switch_sweep(traces, args.mode, args.csv))
    for axis in fig.axes:
        if axis.get_label() != "mains":
            axis.grid(alpha=.25)
    fig.tight_layout()
    if args.mode == "load":
        current, charge, _ = fig.axes[-3:]
        for axis in (current, charge):
            box = axis.get_position()
            axis.set_position([box.x0 + .06*box.width, box.y0, .88*box.width, box.height])
        current.get_legend().set_in_layout(True)
    fig.savefig(args.output, dpi=150, bbox_inches="tight" if args.mode == "load" else None)


if __name__ == "__main__":
    main()
