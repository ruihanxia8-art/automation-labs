"""Headless PID vs MPC benchmark on the upstream differential-drive simulator.

The upstream repository (KoKoLates/differential-wheeled-robots, MIT) provides
Robot, PID, MPC and the square/circle waypoint generators, plus an interactive
OpenCV demo. This script reuses those exact classes but drives them headlessly,
so the comparison can run on a server or in CI and produce numbers instead of
a video window.

Metrics
-------
cross_track_error : distance from the robot to the *ideal reference polyline*
                    (the interactive demo instead plots the distance to the
                    current waypoint, which hides corner cutting)
rms / mean / max  : statistics of that error over the whole run
path_inefficiency : travelled path length / reference path length

Usage
-----
    pwsh -File setup.ps1                  # fetch upstream into ./upstream
    python metrics.py --path square       # writes ./results
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent


def load_upstream(path: str) -> None:
    upstream = Path(path)
    if not upstream.is_absolute():
        upstream = (HERE / upstream).resolve()
    if not (upstream / "robot" / "control.py").exists():
        sys.exit(
            f"upstream simulator not found at {upstream}\n"
            "run:  pwsh -File setup.ps1   (or pass --upstream <dir>)"
        )
    sys.path.insert(0, str(upstream))


def distance_to_polyline(point: tuple[float, float], polyline: list[tuple[int, int]]) -> float:
    """Shortest distance from `point` to the reference polyline."""
    px, py = point
    best = float("inf")
    for (x1, y1), (x2, y2) in zip(polyline[:-1], polyline[1:]):
        dx, dy = x2 - x1, y2 - y1
        seg = dx * dx + dy * dy
        if seg == 0:
            best = min(best, math.hypot(px - x1, py - y1))
            continue
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / seg))
        best = min(best, math.hypot(px - (x1 + t * dx), py - (y1 + t * dy)))
    return best


def reference_length(polyline: list[tuple[int, int]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(polyline[:-1], polyline[1:]))


def simulate(
    kind: str,
    waypoints: list[tuple[int, int]],
    start: tuple[int, int],
    dt: float = 0.5,
    threshold: float = 15.0,
    max_steps: int = 4000,
) -> dict:
    from map import square_path_generator  # noqa: F401  (imported lazily: needs upstream on sys.path)
    from robot import MPC, PID, Robot

    robot = Robot(*start)
    pid = PID(0.5, 0.0, 0.1, 0.9, 0.0, 0.1)
    mpc = MPC(5)

    closed = waypoints + [waypoints[0]]
    index = 0
    rows: list[dict] = []
    t0 = time.perf_counter()

    for step in range(max_steps):
        pose, _ = robot.state
        x, y = float(pose[0, 0]), float(pose[1, 0])

        if index < len(waypoints):
            target = waypoints[index]
            if kind == "pid":
                v, w = pid.update(pose, target)
            else:
                v, w = mpc.update(target, robot)
            waypoint_error = math.dist((x, y), target)
            if waypoint_error < threshold:
                index += 1
        else:
            v, w = 0.0, 0.0
            waypoint_error = 0.0

        rows.append(
            {
                "step": step,
                "t": round(step * dt, 3),
                "x": round(x, 3),
                "y": round(y, 3),
                "v": round(float(v), 4),
                "w": round(float(w), 4),
                "waypoint_index": index,
                "waypoint_error": round(waypoint_error, 3),
                "cross_track_error": round(distance_to_polyline((x, y), closed), 3),
            }
        )

        if index >= len(waypoints):
            break

        robot.set_robot_speeds(v, w)
        robot.update(dt)

    elapsed = time.perf_counter() - t0
    cross = np.array([r["cross_track_error"] for r in rows])
    path_len = sum(
        math.dist((rows[i - 1]["x"], rows[i - 1]["y"]), (rows[i]["x"], rows[i]["y"]))
        for i in range(1, len(rows))
    )
    ideal = reference_length(closed)

    return {
        "controller": kind,
        "completed": index >= len(waypoints),
        "waypoints": len(waypoints),
        "waypoints_reached": min(index, len(waypoints)),
        "steps": len(rows),
        "sim_time_s": round((len(rows) - 1) * dt, 2),
        "wall_time_s": round(elapsed, 2),
        "path_length_px": round(path_len, 1),
        "reference_length_px": round(ideal, 1),
        "path_inefficiency": round(path_len / ideal, 3) if ideal else None,
        "cross_track_mean": round(float(cross.mean()), 3),
        "cross_track_rms": round(float(np.sqrt((cross**2).mean())), 3),
        "cross_track_max": round(float(cross.max()), 3),
        "rows": rows,
    }


def plot(runs: list[dict], reference: list[tuple[int, int]], out: Path) -> None:
    colors = {"pid": "#1f77b4", "mpc": "#d62728"}
    fig, ax = plt.subplots(figsize=(7, 7))
    rx = [p[0] for p in reference]
    ry = [p[1] for p in reference]
    ax.plot(rx + [rx[0]], ry + [ry[0]], "k--", lw=1, label="reference")
    for run in runs:
        ax.plot(
            [r["x"] for r in run["rows"]],
            [r["y"] for r in run["rows"]],
            color=colors.get(run["controller"], "gray"),
            lw=1.4,
            label=run["controller"].upper(),
        )
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title("Trajectory: PID vs MPC")
    ax.set_xlabel("x [px]")
    ax.set_ylabel("y [px]")
    fig.tight_layout()
    fig.savefig(out / "trajectory.png", dpi=140)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 3.5))
    for run in runs:
        ax.plot(
            [r["t"] for r in run["rows"]],
            [r["cross_track_error"] for r in run["rows"]],
            color=colors.get(run["controller"], "gray"),
            lw=1.2,
            label=run["controller"].upper(),
        )
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title("Cross-track error over time")
    ax.set_xlabel("simulation time [s]")
    ax.set_ylabel("error [px]")
    fig.tight_layout()
    fig.savefig(out / "error.png", dpi=140)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="PID vs MPC headless benchmark")
    parser.add_argument("--path", default="square", choices=["square", "circle", "map"])
    parser.add_argument("--map", default="map/maps/map02.txt")
    parser.add_argument("--upstream", default="upstream", help="path to the upstream simulator")
    parser.add_argument("--out", default="results")
    args = parser.parse_args()

    load_upstream(args.upstream)

    from map import circle_path_generator, load_map, square_path_generator

    if args.path == "square":
        waypoints = square_path_generator(125, 125, 250, 30)
        start = (125, 125)
    elif args.path == "circle":
        waypoints = circle_path_generator(250, 250, 120)
        start = (250, 130)
    else:
        waypoints = load_map(args.map)
        start = (50, 50)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    runs = [simulate("pid", waypoints, start), simulate("mpc", waypoints, start)]

    for run in runs:
        with open(out / f"steps_{run['controller']}.csv", "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(run["rows"][0].keys()))
            writer.writeheader()
            writer.writerows(run["rows"])

    summary = [{k: v for k, v in run.items() if k != "rows"} for run in runs]
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    plot(runs, waypoints, out)

    header = (
        f"{'controller':<11}{'steps':>7}{'time(s)':>9}{'path(px)':>10}"
        f"{'ineff':>7}{'mean':>8}{'rms':>8}{'max':>8}"
    )
    print(header)
    print("-" * len(header))
    for s in summary:
        print(
            f"{s['controller'].upper():<11}{s['steps']:>7}{s['sim_time_s']:>9}"
            f"{s['path_length_px']:>10}{s['path_inefficiency']:>7}"
            f"{s['cross_track_mean']:>8}{s['cross_track_rms']:>8}{s['cross_track_max']:>8}"
        )
    print(f"\ncompleted: pid={summary[0]['completed']} mpc={summary[1]['completed']}")
    print(f"artifacts: {out.resolve()}")


if __name__ == "__main__":
    main()
