#!/usr/bin/env python3
"""Summarize paired control simulations and render headless figures."""

import argparse
import csv
from collections import Counter
from pathlib import Path
from statistics import median

SETTINGS = ("proportional", "bench_minimums")
LABELS = {"proportional": "Proportional", "bench_minimums": "Bench minimums"}
COLORS = {"proportional": "#245789", "bench_minimums": "#b9582b"}
STYLES = {"proportional": "-", "bench_minimums": "--"}
TASKS = {
    "point": "Point goal",
    "path": "Drawn path",
    "camera_gap": "Camera dropout",
    "scheduler_gap": "Scheduler pause",
}


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def values(rows, field):
    return [float(row[field]) for row in rows if float(row[field]) >= 0]


def med(rows, field, scale=1):
    samples = values(rows, field)
    return f"{median(samples) / scale:.2f}" if samples else "—"


def interval(samples):
    return f"{min(samples):g}–{max(samples):g}" if min(samples) != max(samples) else f"{samples[0]:g}"


def by_task(rows, task, setting):
    return [row for row in rows if row["task"] == task and row["setting"] == setting]


def paired_summary(rows):
    index = {(row["seed"], row["task"], row["setting"]): row for row in rows}
    keys = {(seed, task) for seed, task, _ in index}
    if not keys or len(index) != len(rows) or len(index) != 2 * len(keys):
        raise ValueError("The simulation output must contain exactly one run per paired setting")
    seeds = {seed for seed, _ in keys}
    if keys != {(seed, task) for seed in seeds for task in TASKS}:
        raise ValueError("The simulation output must contain every task for each seed")

    yield "| Task | Drag | Setting | Reported arrivals | In tolerance at rest | Median arrival (s) | Median final error (mm) | Median heading error (rad) | Median path RMS (mm) |"
    yield "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"
    for task in ("point", "path", "scheduler_gap"):
        for drag in ("low", "high"):
            for setting in SETTINGS:
                trials = [row for row in by_task(rows, task, setting) if row["drag"] == drag]
                if not trials:
                    continue
                arrivals = [row for row in trials if row["outcome"] == "arrived"]
                accurate = [row for row in trials if float(row["final_error_mm"]) <= 5.
                            and (task != "point" or float(row["heading_error_rad"]) <= .03)]
                heading = med(trials, "heading_error_rad") if task == "point" else "—"
                yield (
                    f"| {TASKS[task]} | {drag} | {LABELS[setting]} | {len(arrivals)}/{len(trials)} | "
                    f"{len(accurate)}/{len(trials)} | {med(arrivals, 'arrival_ms', 1000.)} | "
                    f"{med(trials, 'final_error_mm')} | {heading} | {med(trials, 'path_rms_mm')} |"
                )

    yield ""
    yield "| Task | Proportional only | Both | Bench minimums only | Neither |"
    yield "| --- | ---: | ---: | ---: | ---: |"
    for task in ("point", "path", "scheduler_gap"):
        paired = Counter(tuple(index[seed, task, s]["outcome"] == "arrived" for s in SETTINGS)
                         for seed in seeds)
        yield f"| {TASKS[task]} | {paired[True, False]} | {paired[True, True]} | {paired[False, True]} | {paired[False, False]} |"

    yield ""
    yield "| Point arrivals | Median estimated heading error (rad) | Median true heading error at arrival (rad) | Median true heading error at rest (rad) |"
    yield "| --- | ---: | ---: | ---: |"
    for setting in SETTINGS:
        completed = [row for row in by_task(rows, "point", setting) if row["outcome"] == "arrived"]
        yield (f"| {LABELS[setting]} | {med(completed, 'measured_heading_at_arrival_rad')} | "
               f"{med(completed, 'true_heading_at_arrival_rad')} | {med(completed, 'heading_error_rad')} |")

    yield ""
    yield "| Setting | Camera loss to inhibit (ms) | Inhibit to zero duty (ms) | Post-camera commands | Last request to expiry (ms) | Expiry to zero duty (ms) | Scheduler periods skipped per run |"
    yield "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"

    def deltas(trials, end, start):
        return [float(row[end]) - float(row[start]) for row in trials]

    for setting in SETTINGS:
        camera = by_task(rows, "camera_gap", setting)
        scheduler = by_task(rows, "scheduler_gap", setting)
        resumed = len(values(camera, "first_post_gap_ms"))
        yield (
            f"| {LABELS[setting]} | {interval([v - 2000 for v in values(camera, 'inhibit_ms')])} | "
            f"{interval(deltas(camera, 'duty_zero_ms', 'inhibit_ms'))} | {resumed}/{len(camera)} | "
            f"{interval(deltas(scheduler, 'expiry_ms', 'last_pre_gap_motion_ms'))} | "
            f"{interval(deltas(scheduler, 'duty_zero_ms', 'expiry_ms'))} | "
            f"{interval(values(scheduler, 'skipped'))} |"
        )

    yield ""
    yield f"- Minimum sampled clearance to the table edge: {min(float(r['edge_clearance_mm']) for r in rows):.2f} mm."
    yield f"- Minimum sampled clearance between 36 mm robot envelopes: {min(float(r['robot_clearance_mm']) for r in rows):.2f} mm."
    yield f"- Maximum pose age on normal point/path cycles: {max(values([r for r in rows if r['task'] in ('point', 'path')], 'max_pose_age_ms')):g} ms."
    for task in ("point", "path"):
        for setting in SETTINGS:
            trials = by_task(rows, task, setting)
            phases = Counter(row["phase"] for row in trials if row["outcome"] == "timeout")
            if phases:
                counts = ", ".join(f"{phase.replace('_', ' ')} {count}" for phase, count in sorted(phases.items()))
                yield f"- {TASKS[task]}, {LABELS[setting].lower()} ending phases at timeout: {counts}."


def draw_plots(rows, trace, routes, directory):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({
        "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
        "axes.labelcolor": "#253548", "axes.titleweight": "bold",
        "figure.facecolor": "white", "grid.alpha": .24,
    })

    def save(figure, name):
        figure.savefig(directory / name, dpi=170, bbox_inches="tight")
        plt.close(figure)

    def xy(records):
        return [float(row["x_m"]) for row in records], [float(row["y_m"]) for row in records]

    fig, axis = plt.subplots(figsize=(8, 7), layout="constrained")
    seed = int(trace[0]["seed"])
    drag_label = "high drag" if seed % 2 else "low drag"
    fig.suptitle(f"Four robots on the same simulated tabletop\nSeed {seed} · {drag_label}",
                 fontsize=14, fontweight="bold")
    for route_index, (task, title) in enumerate(TASKS.items()):
        planned = [row for row in routes if row["task"] == task]
        route_x, route_y = xy(planned)
        axis.plot(route_x, route_y, "--", color="#6d7680", marker="x", linewidth=1.1,
                  label="Drawing or goal" if route_index == 0 else None)
        for setting in SETTINGS:
            trial_x, trial_y = xy(by_task(trace, task, setting))
            color = COLORS[setting]
            axis.plot(trial_x, trial_y, color=color, linestyle=STYLES[setting], linewidth=1.8,
                      label=LABELS[setting] if route_index == 0 else None)
            axis.scatter(trial_x[-1], trial_y[-1], color=color, s=22, zorder=3)
        axis.text(.96, route_y[0] + .077, title, ha="right", color="#253548")
    axis.set(xlim=(0, 1), ylim=(0, 1), aspect="equal", xlabel="Table x (m)", ylabel="Table y (m)")
    axis.grid()
    axis.legend(loc="upper center", bbox_to_anchor=(.5, -.11), ncols=3, frameon=False)
    save(fig, "workspace.png")

    fig, axes = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    fig.suptitle("Settled errors across paired runs", fontsize=15, fontweight="bold")
    fields = (("point", "final_error_mm", "Point position", "Position error (mm)", 5),
              ("path", "final_error_mm", "Path endpoint", "Position error (mm)", 5),
              ("point", "heading_error_rad", "Point heading", "Heading error (rad)", .03))
    for axis, (task, field, title, label, tolerance) in zip(axes, fields):
        for setting in SETTINGS:
            for drag, style in (("low", "-"), ("high", "--")):
                errors = sorted(max(1e-6, float(row[field])) for row in by_task(rows, task, setting)
                                if row["drag"] == drag)
                if errors:
                    axis.step(errors, [(i + 1) / len(errors) for i in range(len(errors))],
                              where="post", color=COLORS[setting], linestyle=style,
                              label=f"{LABELS[setting]}, {drag} drag")
        axis.axvline(tolerance, color="#666", linewidth=1, linestyle=":")
        axis.set(xscale="log", xlabel=label, ylabel="Fraction of runs", title=title, ylim=(0, 1.04))
        axis.grid()
    handles, labels = axes[-1].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc="outside lower center", ncols=4, fontsize=9)
    save(fig, "settled-errors.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4), layout="constrained", sharey=True)
    fig.suptitle("Firmware output during feedback and scheduler interruptions", fontsize=14, fontweight="bold")
    for axis, task, end in zip(axes, ("camera_gap", "scheduler_gap"), (2.6, 2.5)):
        axis.axvspan(2, end, color="#adb8c4", alpha=.35, label="Interruption")
        for setting in SETTINGS:
            samples = by_task(trace, task, setting)
            axis.plot([float(row["t_ms"]) / 1000 for row in samples],
                      [max(abs(float(row["m1_duty"])), abs(float(row["m2_duty"]))) for row in samples],
                      color=COLORS[setting], linestyle=STYLES[setting], label=LABELS[setting])
        axis.set(xlim=(1.65, 3.2), xlabel="Time (s)", title=TASKS[task])
        axis.grid()
    axes[0].set_ylabel("Largest absolute PWM duty (counts)")
    axes[1].legend(frameon=False, loc="upper right", fontsize=8)
    save(fig, "interruptions.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="directory with runs.csv, trace.csv and routes.csv")
    parser.add_argument("--plots", action="store_true", help="render PNG figures with matplotlib")
    args = parser.parse_args()
    rows = read_csv(args.directory / "runs.csv")
    print("\n".join(paired_summary(rows)))
    if args.plots:
        draw_plots(rows, read_csv(args.directory / "trace.csv"),
                   read_csv(args.directory / "routes.csv"), args.directory)


if __name__ == "__main__":
    main()
