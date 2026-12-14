#!/usr/bin/env python3
"""Summarize paired control simulations and render headless figures."""

import argparse
import csv
from collections import Counter
from pathlib import Path
from statistics import median

LABELS = {
    "proportional": "Proportional",
    "legacy_bench": "Previous bench",
    "bench_minimums": "Bench minimums",
    "bench_turn_plus_50_percent": "Bench +50% turn",
    "bench_matched_wheel_cap": "Matched 0.15 m/s wheels",
    "bench_turn_cap_7_5": "7.5 rad/s cap",
    "bench_forward_0_15": "0.15 / 0.10 m/s forward",
}
COLORS = dict(zip(LABELS, ("#245789", "#858287", "#b9582b", "#147f6c",
                          "#4e6382", "#7852a5", "#b52859")))
STYLES = dict(zip(LABELS, ("-", ":", "--", "-.", ":", "--", "-")))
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


def med(rows, field, scale=1, precision=2):
    samples = values(rows, field)
    return f"{median(samples) / scale:.{precision}f}" if samples else "—"


def interval(samples):
    if not samples:
        return "—"
    return f"{min(samples):g}–{max(samples):g}" if min(samples) != max(samples) else f"{samples[0]:g}"


def by_task(rows, task, setting):
    return [row for row in rows if row["task"] == task and row["setting"] == setting]


def position_tolerance_mm(row):
    return float(row.get("position_tolerance_mm", 5.))


def paired_summary(rows):
    settings = [name for name in LABELS if any(row["setting"] == name for row in rows)]
    index = {(row["seed"], row["task"], row["setting"]): row for row in rows}
    keys = {(seed, task) for seed, task, _ in index}
    if len(settings) < 2 or not keys or len(index) != len(rows) or len(index) != len(settings) * len(keys):
        raise ValueError("The simulation output must contain exactly one run per paired setting")
    seeds = {seed for seed, _ in keys}
    if keys != {(seed, task) for seed in seeds for task in TASKS}:
        raise ValueError("The simulation output must contain every task for each seed")

    intervals = {row["disturbance_interval_ms"] for row in rows if "disturbance_interval_ms" in row}
    if len(intervals) == 1:
        yield f"Wheel disturbance redraw interval: {intervals.pop()} ms."
        yield ""

    tolerances = {position_tolerance_mm(row) for row in rows}
    if len(tolerances) == 1:
        yield f"Position tolerance at rest: {tolerances.pop():g} mm."
        yield ""

    limits_settings = [setting for setting in settings
                       if "peak_command_mps" in by_task(rows, "point", setting)[0]]
    if limits_settings:
        yield "| Setting | Peak forward command (m/s) | Peak turn command (rad/s) | Peak modeled forward speed (m/s) | Commands above 0.10 m/s | Commands above 5 rad/s |"
        yield "| --- | ---: | ---: | ---: | ---: | ---: |"
        for setting in limits_settings:
            trials = [row for row in rows if row["setting"] == setting]
            speeds = [max(values(trials, field))
                      for field in ("peak_command_mps", "peak_command_rad_s", "peak_actual_mps")]
            counts = [sum(int(row[field]) for row in trials)
                      for field in ("commands_above_0_10_mps", "commands_above_5_rad_s")]
            yield (f"| {LABELS[setting]} | {speeds[0]:.3f} | {speeds[1]:.2f} | "
                   f"{speeds[2]:.3f} | {counts[0]} | {counts[1]} |")
        yield ""

    yield "| Task | Drag | Setting | Reported arrivals | In tolerance at rest | Median arrival (s) | Median final error (mm) | Median heading error (rad) | Median path RMS (mm) |"
    yield "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"
    for task in ("point", "path", "scheduler_gap"):
        for drag in ("low", "high"):
            for setting in settings:
                trials = [row for row in by_task(rows, task, setting) if row["drag"] == drag]
                if not trials:
                    continue
                arrivals = [row for row in trials if row["outcome"] == "arrived"]
                accurate = [row for row in trials if float(row["final_error_mm"]) <= position_tolerance_mm(row)
                            and (task != "point" or float(row["heading_error_rad"]) <= .03)]
                heading = med(trials, "heading_error_rad") if task == "point" else "—"
                yield (
                    f"| {TASKS[task]} | {drag} | {LABELS[setting]} | {len(arrivals)}/{len(trials)} | "
                    f"{len(accurate)}/{len(trials)} | {med(arrivals, 'arrival_ms', 1000.)} | "
                    f"{med(trials, 'final_error_mm')} | {heading} | {med(trials, 'path_rms_mm')} |"
                )

    yield ""
    if any("path_max_mm" in row for row in rows):
        yield "| Task | Route | Drag | Setting | Trials with pursuit | Median arrival (s) | Median RMS (mm) | Median mean error (mm) | Maximum error (mm) | Median path-length ratio on arrival |"
        yield "| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"
        for task in ("path", "scheduler_gap"):
            for geometry in ("straight", "curve", "s_turn", "mixed"):
                for drag in ("low", "high"):
                    for setting in settings:
                        trials = [row for row in by_task(rows, task, setting)
                                  if row["drag"] == drag and row["route_geometry"] == geometry]
                        if trials:
                            errors = [value for value in values(trials, "path_max_mm") if value >= 0.]
                            maximum = f"{max(errors):.2f}" if errors else "—"
                            arrivals = [row for row in trials if row["outcome"] == "arrived"]
                            yield (f"| {TASKS[task]} | {geometry} | {drag} | {LABELS[setting]} | "
                                   f"{len(errors)}/{len(trials)} | {med(arrivals, 'arrival_ms', 1000.)} | "
                                   f"{med(trials, 'path_rms_mm')} | {med(trials, 'path_mean_mm')} | "
                                   f"{maximum} | {med(arrivals, 'path_length_ratio')} |")
        yield ""
    yield "| Path setting | High-drag first-waypoint handoffs | High-drag endpoint arrivals |"
    yield "| --- | ---: | ---: |"
    for setting in settings:
        high_drag = [row for row in by_task(rows, "path", setting) if row["drag"] == "high"]
        handoffs = sum(row["phase"] != "approach_start" for row in high_drag)
        arrivals = sum(row["outcome"] == "arrived" for row in high_drag)
        yield f"| {LABELS[setting]} | {handoffs}/{len(high_drag)} | {arrivals}/{len(high_drag)} |"

    use_counts = [setting for setting in settings if by_task(rows, "point", setting)[0].get("pulse_commands") is not None]
    if use_counts:
        yield ""
        yield "| Setting | Cruise commands at forward minimum | Coarse turns at angular minimum | Precision pulses |"
        yield "| --- | ---: | ---: | ---: |"
        for setting in use_counts:
            trials = [row for row in rows if row["setting"] == setting]
            counts = [sum(int(row[field]) for row in trials)
                      for field in ("at_forward_minimum", "at_turn_minimum", "pulse_commands")]
            yield f"| {LABELS[setting]} | {counts[0]} | {counts[1]} | {counts[2]} |"

    yield ""
    yield "| Point arrivals | Median estimated heading error (rad) | Median true heading error at arrival (rad) | Median true heading error at rest (rad) |"
    yield "| --- | ---: | ---: | ---: |"
    for setting in settings:
        completed = [row for row in by_task(rows, "point", setting) if row["outcome"] == "arrived"]
        yield (f"| {LABELS[setting]} | {med(completed, 'measured_heading_at_arrival_rad', precision=3)} | "
               f"{med(completed, 'true_heading_at_arrival_rad', precision=3)} | "
               f"{med(completed, 'heading_error_rad', precision=3)} |")

    yield ""
    yield "| Setting | Camera loss to inhibit (ms) | Inhibit to zero duty (ms) | Post-camera commands | Scheduler expiries | Last request to expiry (ms) | Expiry to zero duty (ms) | Scheduler periods skipped per run |"
    yield "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"

    def deltas(trials, end, start):
        return [float(row[end]) - float(row[start]) for row in trials
                if float(row[end]) >= 0 and float(row[start]) >= 0]

    for setting in settings:
        camera = by_task(rows, "camera_gap", setting)
        scheduler = by_task(rows, "scheduler_gap", setting)
        last_request = "last_pre_gap_request_ms" if "last_pre_gap_request_ms" in scheduler[0] else "last_pre_gap_motion_ms"
        resumed = len(values(camera, "first_post_gap_ms"))
        yield (
            f"| {LABELS[setting]} | {interval([v - 2000 for v in values(camera, 'inhibit_ms')])} | "
            f"{interval(deltas(camera, 'duty_zero_ms', 'inhibit_ms'))} | {resumed}/{len(camera)} | "
            f"{len(values(scheduler, 'expiry_ms'))}/{len(scheduler)} | "
            f"{interval(deltas(scheduler, 'expiry_ms', last_request))} | "
            f"{interval(deltas(scheduler, 'duty_zero_ms', 'expiry_ms'))} | "
            f"{interval(values(scheduler, 'skipped'))} |"
        )

    yield ""
    yield f"- Minimum sampled clearance to the table edge: {min(float(r['edge_clearance_mm']) for r in rows):.2f} mm."
    yield f"- Minimum sampled clearance between 36 mm robot envelopes: {min(float(r['robot_clearance_mm']) for r in rows):.2f} mm."
    yield f"- Maximum pose age on normal point/path cycles: {max(values([r for r in rows if r['task'] in ('point', 'path')], 'max_pose_age_ms')):g} ms."
    for task in ("point", "path"):
        for setting in settings:
            trials = by_task(rows, task, setting)
            phases = Counter(row["phase"] for row in trials if row["outcome"] == "timeout")
            if phases:
                counts = ", ".join(f"{phase.replace('_', ' ')} {count}" for phase, count in sorted(phases.items()))
                yield f"- {TASKS[task]}, {LABELS[setting].lower()} ending phases at timeout: {counts}."


def draw_plots(rows, trace, routes, directory):
    seed = trace[0]["seed"]
    trace = [row for row in trace if row["seed"] == seed]
    routes = [row for row in routes if row.get("seed", seed) == seed]
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    settings = [name for name in LABELS if any(row["setting"] == name for row in rows)]
    traced_settings = [name for name in settings if any(row["setting"] == name for row in trace)]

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
        for setting in traced_settings:
            trial_x, trial_y = xy(by_task(trace, task, setting))
            color = COLORS[setting]
            axis.plot(trial_x, trial_y, color=color, linestyle=STYLES[setting], linewidth=1.8,
                      label=LABELS[setting] if route_index == 0 else None)
            axis.scatter(trial_x[-1], trial_y[-1], color=color, s=22, zorder=3)
        axis.text(.96, route_y[0] + .077, title, ha="right", color="#253548")
    axis.set(xlim=(0, 1), ylim=(0, 1), aspect="equal", xlabel="Table x (m)", ylabel="Table y (m)")
    axis.grid()
    axis.legend(loc="upper center", bbox_to_anchor=(.5, -.11), ncols=2, frameon=False)
    save(fig, "workspace.png")

    fig, axes = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    fig.suptitle("Settled errors across paired runs", fontsize=15, fontweight="bold")
    position_tolerances = sorted({position_tolerance_mm(row) for row in rows})
    fields = (("point", "final_error_mm", "Point position", "Position error (mm)", position_tolerances),
              ("path", "final_error_mm", "Path endpoint", "Position error (mm)", position_tolerances),
              ("point", "heading_error_rad", "Point heading", "Heading error (rad)", (.03,)))
    for axis, (task, field, title, label, tolerances) in zip(axes, fields):
        for setting in settings:
            for drag, style in (("low", "-"), ("high", "--")):
                errors = sorted(max(1e-6, float(row[field])) for row in by_task(rows, task, setting)
                                if row["drag"] == drag)
                if errors:
                    axis.step(errors, [(i + 1) / len(errors) for i in range(len(errors))],
                              where="post", color=COLORS[setting], linestyle=style,
                              label=f"{LABELS[setting]}, {drag} drag")
        for tolerance in tolerances:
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
        for setting in traced_settings:
            samples = by_task(trace, task, setting)
            axis.plot([float(row["t_ms"]) / 1000 for row in samples],
                      [max(abs(float(row["m1_duty"])), abs(float(row["m2_duty"]))) for row in samples],
                      color=COLORS[setting], linestyle=STYLES[setting], label=LABELS[setting])
        axis.set(xlim=(1.65, 3.2), xlabel="Time (s)", title=TASKS[task])
        axis.grid()
    axes[0].set_ylabel("Largest absolute PWM duty (counts)")
    axes[1].legend(frameon=False, loc="upper right", fontsize=8)
    save(fig, "interruptions.png")

    wheels = by_task(trace, "path", "bench_forward_0_15")
    if wheels and "left_drift_fraction" in wheels[0]:
        wheels = [row for row in wheels if int(row["t_ms"]) <= 8000]
        t = [int(row["t_ms"]) / 1000 for row in wheels]
        interval = int(wheels[0].get("disturbance_interval_ms", "5"))
        fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True, layout="constrained")
        fig.suptitle(f"Independent wheel variation on a drawn path\nSeed {seed} · {drag_label} · {interval / 1000:g} s redraw",
                     fontsize=14, fontweight="bold")
        for side, color in zip(("left", "right"), ("#245789", "#b9582b")):
            axes[0].plot(t, [100 * float(row[f"{side}_drift_fraction"]) for row in wheels],
                         color=color, label=f"{side.capitalize()} wheel", linewidth=1)
            if interval >= 1000 and f"{side}_disturbance_fraction" in wheels[0]:
                axes[0].step(t, [100 * float(row[f"{side}_disturbance_fraction"]) for row in wheels],
                             where="post", color=color, alpha=.5, linestyle="--")
            axes[1].plot(t, [float(row[f"{side}_mps"]) for row in wheels], color=color, linewidth=1.1)
        axes[0].set_ylabel("Speed disturbance (%)")
        if interval >= 1000 and "left_disturbance_fraction" in wheels[0]:
            axes[0].set_title("Dashed: held draw   Solid: filtered disturbance", loc="left", fontsize=9)
        axes[1].set(xlabel="Time (s)", ylabel="Simulated wheel speed (m/s)")
        axes[0].legend(frameon=False, loc="upper right")
        for axis in axes:
            axis.grid()
        save(fig, "wheel-variation.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="directory with runs.csv, trace.csv and routes.csv")
    parser.add_argument("--baseline", type=Path, help="previous simulator output directory with two settings")
    parser.add_argument("--plots", action="store_true", help="render PNG figures with matplotlib")
    args = parser.parse_args()
    rows = read_csv(args.directory / "runs.csv")
    if args.baseline:
        previous = read_csv(args.baseline / "runs.csv")
        for row in previous:
            if row["setting"] == "bench_minimums":
                rows.append({**row, "setting": "legacy_bench"})
    print("\n".join(paired_summary(rows)))
    if args.plots:
        draw_plots(rows, read_csv(args.directory / "trace.csv"),
                   read_csv(args.directory / "routes.csv"), args.directory)


if __name__ == "__main__":
    main()
