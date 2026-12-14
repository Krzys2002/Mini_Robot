#!/usr/bin/env python3
"""Tune Mini Robot's visual controller against the offline firmware-backed simulator."""

import argparse
import csv
from dataclasses import asdict, dataclass
from itertools import product
import json
from pathlib import Path
from statistics import median
import subprocess
from tempfile import TemporaryDirectory

INTERVALS_MS = (1000, 2000)
TASKS = ("point", "path", "camera_gap", "scheduler_gap")
DRAG_LEVELS = ("low", "high")
LEGACY_POSITION_TOLERANCE_MM = 5.
HEADING_TOLERANCE_RAD = .03


@dataclass(frozen=True)
class Tuning:
    forward_gain: float = 1.
    bearing_gain: float = 3.
    final_heading_gain: float = 2.
    lookahead_m: float = .06


@dataclass(frozen=True)
class Evaluation:
    points_by_condition: tuple[int, ...]
    paths_by_condition: tuple[int, ...]
    false_arrivals: int
    median_point_time_ms: float
    median_high_drag_path_time_ms: float
    median_high_drag_rms_mm: float
    intervention_failures: int

    @property
    def rank(self):
        return (sum(self.points_by_condition), min(self.points_by_condition),
                -self.median_high_drag_path_time_ms, -self.median_high_drag_rms_mm,
                -self.median_point_time_ms)

    def can_replace(self, baseline):
        # Each path and scheduler-pause group must preserve verified completions.
        return (self.intervention_failures == 0
                and self.false_arrivals <= baseline.false_arrivals
                and all(new >= old for new, old in zip(self.paths_by_condition, baseline.paths_by_condition, strict=True)))


def verified(row):
    return (row["outcome"] == "arrived"
            and float(row["final_error_mm"]) <= float(row.get("position_tolerance_mm", LEGACY_POSITION_TOLERANCE_MM))
            and (row["task"] != "point" or float(row["heading_error_rad"]) <= HEADING_TOLERANCE_RAD))


def scheduler_pause_verified(row):
    start = int(row["scheduler_pause_start_ms"])
    resume = int(row["scheduler_resume_ms"])
    expiry = int(row["expiry_ms"])
    zero = int(row["duty_zero_ms"])
    if not (start <= zero < resume <= int(row["first_post_gap_ms"]) and int(row["skipped"]) > 0):
        return False
    if row["active_at_scheduler_pause"] == "1":
        return start <= expiry <= min(zero, int(row["scheduler_expiry_deadline_ms"]))
    return row["active_at_scheduler_pause"] == "0"


def evaluate(binary, tuning, first_seed, count, directory):
    groups = {}
    false_arrivals = 0
    intervention_failures = 0
    point_times, high_times, high_errors = [], [], []
    expected = {(seed, task) for seed in range(first_seed, first_seed + count) for task in TASKS}
    for interval in INTERVALS_MS:
        subprocess.run(
            [str(binary), "--tune", str(directory), str(first_seed), str(count), str(interval),
             *(str(value) for value in asdict(tuning).values())],
            check=True, stdout=subprocess.DEVNULL, timeout=60,
        )
        with (directory / "runs.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        if (len(rows) != len(expected)
                or {(int(row["seed"]), row["task"]) for row in rows} != expected
                or any(int(row["disturbance_interval_ms"]) != interval for row in rows)):
            raise ValueError(f"Incomplete or mismatched simulator output for {interval} ms")
        for row in rows:
            task, drag, geometry = row["task"], row["drag"], row["route_geometry"]
            key = interval, task, drag, geometry
            groups.setdefault(key, 0)
            complete = verified(row)
            if complete:
                groups[key] += 1
                if task == "point":
                    point_times.append(int(row["arrival_ms"]))
                if task == "path" and drag == "high":
                    high_times.append(int(row["arrival_ms"]))
            false_arrivals += row["outcome"] == "arrived" and not complete
            if task == "path" and drag == "high" and float(row["path_rms_mm"]) >= 0.:
                high_errors.append(float(row["path_rms_mm"]))
            # Bounds and interruption checks use simulator truth and its command
            # trace. The firmware/desktop watchdog hardware is outside this model.
            failed = (row["stop_submitted"] != "1" or float(row["edge_clearance_mm"]) < 0.
                      or float(row["robot_clearance_mm"]) < 0.)
            if task == "camera_gap":
                failed |= (row["outcome"] != "tracking_inhibited" or int(row["first_post_gap_ms"]) >= 0
                           or int(row["inhibit_ms"]) < 0 or int(row["duty_zero_ms"]) < int(row["inhibit_ms"]))
            if task == "scheduler_gap":
                failed |= not scheduler_pause_verified(row)
            intervention_failures += failed

    def counts(tasks):
        return tuple(count for key, count in sorted(groups.items()) if key[1] in tasks)

    return Evaluation(counts(("point",)), counts(("path", "scheduler_gap")), false_arrivals,
                      median(point_times) if point_times else 24000.,
                      median(high_times) if high_times else 24000.,
                      median(high_errors) if high_errors else 1000., intervention_failures)


def candidates():
    return (Tuning(*values) for values in product((.8, 1., 1.25), (2., 3., 4.5),
                                                 (1.5, 2., 3.),
                                                 (.045, .06, .08)))


def autotune(binary, output, train_seeds=64, holdout_seeds=64):
    """Return a tuning only after testing it against the default on disjoint seeds."""
    if any(not 2 <= count <= 10000 or count % 2 for count in (train_seeds, holdout_seeds)):
        raise ValueError("Seed counts must be even and between 2 and 10000")
    binary = binary.resolve(strict=True)
    default = Tuning()
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix="candidates-", dir=output) as temp:
        directory = Path(temp)
        training_default = evaluate(binary, default, 0, train_seeds, directory)
        results = [(default, training_default)]
        for tuning in candidates():
            if tuning != default:
                results.append((tuning, evaluate(binary, tuning, 0, train_seeds, directory)))
        if not training_default.can_replace(training_default):
            raise ValueError("The training baseline failed the simulated interruption or clearance checks")
        ordered = sorted(results, key=lambda row: row[1].rank, reverse=True)
        winner, training_winner = next(row for row in ordered if row[1].can_replace(training_default))

        holdout_default = evaluate(binary, default, train_seeds, holdout_seeds, directory)
        if not holdout_default.can_replace(holdout_default):
            raise ValueError("The holdout baseline failed the simulated interruption or clearance checks")
        holdout_winner = (evaluate(binary, winner, train_seeds, holdout_seeds, directory)
                          if winner != default else holdout_default)

    reasons = []
    if winner == default:
        reasons.append("No eligible candidate outscored the default on the training seeds.")
    else:
        if not holdout_winner.can_replace(holdout_default):
            reasons.append("The candidate regressed on verified path arrivals, arrival accuracy, or intervention checks.")
        conditions = len(DRAG_LEVELS)
        for index, interval in enumerate(INTERVALS_MS):
            group = slice(index * conditions, (index + 1) * conditions)
            if sum(holdout_winner.points_by_condition[group]) < sum(holdout_default.points_by_condition[group]):
                reasons.append(f"Verified point arrivals fell at the {interval / 1000:g} s disturbance interval.")
        if holdout_winner.rank <= holdout_default.rank:
            reasons.append("The candidate did not outscore the baseline across the holdout runs.")
    accepted = not reasons
    report = {
        "accepted": accepted,
        "rejection_reasons": reasons,
        "recommended": asdict(winner if accepted else default),
        "training_winner": asdict(winner),
        "candidates": len(results),
        "eligible_candidates": sum(result.can_replace(training_default) for _, result in results),
        "intervals_ms": INTERVALS_MS,
        "training_seeds": [0, train_seeds - 1],
        "holdout_seeds": [train_seeds, train_seeds + holdout_seeds - 1],
        "training_default": asdict(training_default),
        "training_winner_performance": asdict(training_winner),
        "holdout_default": asdict(holdout_default),
        "holdout_winner": asdict(holdout_winner),
    }
    (output / "recommendation.json").write_text(json.dumps(report, indent=2) + "\n")
    with (output / "candidates.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow((*asdict(default), "eligible", "verified_points", "verified_path_and_pause",
                         "false_arrivals", "median_point_time_ms", "median_high_drag_path_time_ms",
                         "median_high_drag_rms_mm", "intervention_failures"))
        for tuning, result in ordered:
            writer.writerow((*asdict(tuning).values(), result.can_replace(training_default),
                             sum(result.points_by_condition), sum(result.paths_by_condition),
                             result.false_arrivals, result.median_point_time_ms,
                             result.median_high_drag_path_time_ms, result.median_high_drag_rms_mm,
                             result.intervention_failures))
    return report


def print_report(report):
    print(f'# Offline controller auto-tune\n\nEvaluated {report["candidates"]} settings at 1 s and 2 s wheel disturbances.')
    print(f'Training seeds {report["training_seeds"][0]}–{report["training_seeds"][1]} and '
          f'holdout seeds {report["holdout_seeds"][0]}–{report["holdout_seeds"][1]}.\n')
    print('| Evaluation | Verified point arrivals | Verified paths and post-pause paths | Median high-drag path (s) | Cross-track RMS (mm) |')
    print('| --- | ---: | ---: | ---: | ---: |')
    fields = ("training_default", "training_winner_performance", "holdout_default", "holdout_winner")
    for label, field in zip(("Training baseline", "Training winner", "Holdout baseline", "Holdout candidate"), fields):
        result = report[field]
        print(f'| {label} | {sum(result["points_by_condition"])} | {sum(result["paths_by_condition"])} | '
              f'{result["median_high_drag_path_time_ms"] / 1000:.3f} | {result["median_high_drag_rms_mm"]:.2f} |')
    print()
    if report["accepted"]:
        print("The candidate improved the holdout results and passed the simulated checks.")
    else:
        print("The tuner kept the baseline.\n")
        for reason in report["rejection_reasons"]:
            print(f"- {reason}")
    tuning = report["recommended"]
    print(f'\nForward gain **{tuning["forward_gain"]:g}/s**, bearing gain **{tuning["bearing_gain"]:g}/s**, '
          f'final heading gain **{tuning["final_heading_gain"]:g}/s**, and '
          f'path lookahead **{tuning["lookahead_m"]:g} m**.')
    print("\nThese values were evaluated in simulation with the 0.15 m/s forward cap, "
          "0.10 m/s forward minimum, and 5 rad/s turn cap.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulator", type=Path)
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--train-seeds", type=int, default=64)
    parser.add_argument("--holdout-seeds", type=int, default=64)
    args = parser.parse_args()
    try:
        report = autotune(args.simulator, args.output_directory, args.train_seeds, args.holdout_seeds)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")
    print_report(report)


if __name__ == "__main__":
    main()
