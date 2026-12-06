"""MPC tuning sweep for the differential-drive tracking experiment.

The upstream MPC hard-codes its weights (Q, R, Rd) and the prediction window.
Nothing has ever been tuned for this path, which is why the baseline MPC cuts
corners. This script sweeps those knobs on the *same* path and start pose as
metrics.py, then reports the best configuration next to the PID baseline.

Two stages:
  A. window x position weight (Q scale)
  B. corner speed limit on top of the best stage-A config

Outputs results/tuning.csv, results/tuning.png and results/tuned_compare.png.
Upstream code is never modified: the MPC object's attributes are set from the
outside, and the speed limit wraps the controller call.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from metrics import distance_to_polyline, load_upstream, reference_length

DT = 0.5
THRESHOLD = 15.0
START = (125, 125)


def run_controller(kind: str, waypoints, params: dict) -> dict:
    from map import square_path_generator  # noqa: F401
    from robot import MPC, PID, Robot

    robot = Robot(*START)
    pid = PID(0.5, 0.0, 0.1, 0.9, 0.0, 0.1)
    mpc = None
    if kind != "pid":
        mpc = MPC(params.get("window", 5))
        q = params.get("q", 1.0)
        r = params.get("r", 0.01)
        rd = params.get("rd", (0.01, 1.0))
        mpc.Q = np.diag([q, q])
        mpc.R = np.diag([r, r])
        mpc.Rd = np.diag(list(rd))

    speed_factor = params.get("speed_factor", 1.0)
    w_threshold = params.get("w_threshold", 1.0)
    closed = waypoints + [waypoints[0]]

    index = 0
    rows: list[dict] = []
    for step in range(4000):
        pose, _ = robot.state
        x, y = float(pose[0, 0]), float(pose[1, 0])

        if index < len(waypoints):
            target = waypoints[index]
            if kind == "pid":
                v, w = pid.update(pose, target)
            else:
                v, w = mpc.update(target, robot)
                if speed_factor < 1.0 and abs(w) > w_threshold:
                    v *= speed_factor
            wp_err = math.dist((x, y), target)
            if wp_err < THRESHOLD:
                index += 1
        else:
            v, w = 0.0, 0.0
            wp_err = 0.0

        rows.append(
            {
                "t": round(step * DT, 3),
                "x": round(x, 3),
                "y": round(y, 3),
                "cross_track_error": round(distance_to_polyline((x, y), closed), 3),
            }
        )
        if index >= len(waypoints):
            break
        robot.set_robot_speeds(v, w)
        robot.update(DT)

    cross = np.array([r["cross_track_error"] for r in rows])
    path_len = sum(
        math.dist((rows[i - 1]["x"], rows[i - 1]["y"]), (rows[i]["x"], rows[i]["y"]))
        for i in range(1, len(rows))
    )
    ideal = reference_length(closed)
    return {
        "steps": len(rows),
        "sim_time_s": round((len(rows) - 1) * DT, 2),
        "completed": index >= len(waypoints),
        "path_inefficiency": round(path_len / ideal, 3),
        "mean": round(float(cross.mean()), 3),
        "rms": round(float(np.sqrt((cross**2).mean())), 3),
        "max": round(float(cross.max()), 3),
    }


def stage_a(waypoints) -> tuple[list[dict], dict]:
    records = []
    for window in (5, 8):
        for q in (1.0, 10.0, 50.0, 200.0):
            m = run_controller("mpc", waypoints, {"window": window, "q": q})
            records.append({"stage": "A", "window": window, "q": q, "speed_factor": 1.0,
                            "w_threshold": 1.0, **m})
            print(f"A window={window:>2} q={q:>5} steps={m['steps']:>4} "
                  f"mean={m['mean']:>6} max={m['max']:>6} done={m['completed']}")
    best = min([r for r in records if r["completed"]], key=lambda r: (r["mean"], r["max"]))
    return records, best


def stage_b(waypoints, best_a: dict) -> tuple[list[dict], dict]:
    records = []
    for factor in (1.0, 0.8, 0.6, 0.4):
        for w_thr in (1.0,):
            params = {"window": best_a["window"], "q": best_a["q"],
                      "speed_factor": factor, "w_threshold": w_thr}
            m = run_controller("mpc", waypoints, params)
            records.append({"stage": "B", "window": best_a["window"], "q": best_a["q"],
                            "speed_factor": factor, "w_threshold": w_thr, **m})
            print(f"B factor={factor:>4} w>{w_thr:>3} steps={m['steps']:>4} "
                  f"mean={m['mean']:>6} max={m['max']:>6} done={m['completed']}")
    best = min([r for r in records if r["completed"]], key=lambda r: (r["mean"], r["max"]))
    return records, best


def plot_tuning(records: list[dict], out: Path, pid: dict) -> None:
    fig, ax = plt.subplots(figsize=(7, 4))
    for window in sorted({r["window"] for r in records}):
        pts = [r for r in records if r["window"] == window]
        ax.plot([r["q"] for r in pts], [r["mean"] for r in pts], "o-", label=f"MPC window={window}")
    ax.axhline(pid["mean"], color="k", ls="--", lw=1, label="PID baseline")
    ax.set_xscale("log")
    ax.set_xlabel("Q position weight (log scale)")
    ax.set_ylabel("mean cross-track error [px]")
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title("MPC tuning: position weight vs tracking error")
    fig.tight_layout()
    fig.savefig(out / "tuning.png", dpi=140)
    plt.close(fig)


def plot_compare(waypoints, configs: list[tuple[str, str, dict]], out: Path) -> None:
    fig, ax = plt.subplots(figsize=(6, 6))
    xs = [p[0] for p in waypoints] + [waypoints[0][0]]
    ys = [p[1] for p in waypoints] + [waypoints[0][1]]
    ax.plot(xs, ys, "k--", lw=1, label="reference")
    colors = ["#1f77b4", "#d62728", "#2ca02c"]
    for (label, kind, params), color in zip(configs, colors):
        from robot import MPC, PID, Robot  # noqa: F401
        traj = run_trajectory(kind, waypoints, params)
        ax.plot([p[0] for p in traj], [p[1] for p in traj], color=color, lw=1.4, label=label)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title("Trajectories: baseline vs tuned")
    fig.tight_layout()
    fig.savefig(out / "tuned_compare.png", dpi=140)
    plt.close(fig)


def run_trajectory(kind: str, waypoints, params: dict) -> list[tuple[float, float]]:
    from robot import MPC, PID, Robot

    robot = Robot(*START)
    pid = PID(0.5, 0.0, 0.1, 0.9, 0.0, 0.1)
    mpc = None
    if kind != "pid":
        mpc = MPC(params.get("window", 5))
        q = params.get("q", 1.0)
        mpc.Q = np.diag([q, q])
    factor = params.get("speed_factor", 1.0)
    w_thr = params.get("w_threshold", 1.0)

    index = 0
    traj = []
    for _ in range(4000):
        pose, _ = robot.state
        traj.append((float(pose[0, 0]), float(pose[1, 0])))
        if index >= len(waypoints):
            break
        target = waypoints[index]
        if kind == "pid":
            v, w = pid.update(pose, target)
        else:
            v, w = mpc.update(target, robot)
            if factor < 1.0 and abs(w) > w_thr:
                v *= factor
        if math.dist(traj[-1], target) < THRESHOLD:
            index += 1
        robot.set_robot_speeds(v, w)
        robot.update(DT)
    return traj


def main() -> None:
    parser = argparse.ArgumentParser(description="MPC tuning sweep")
    parser.add_argument("--upstream", default="upstream")
    parser.add_argument("--out", default="results")
    args = parser.parse_args()

    load_upstream(args.upstream)
    from map import square_path_generator

    waypoints = square_path_generator(125, 125, 250, 30)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    pid = run_controller("pid", waypoints, {})
    base_mpc = run_controller("mpc", waypoints, {"window": 5, "q": 1.0})
    print(f"PID   steps={pid['steps']} mean={pid['mean']} max={pid['max']}")
    print(f"MPC*  steps={base_mpc['steps']} mean={base_mpc['mean']} max={base_mpc['max']}")

    rec_a, best_a = stage_a(waypoints)
    rec_b, best_b = stage_b(waypoints, best_a)

    final = min([best_a, best_b], key=lambda r: (r["mean"], r["max"]))
    all_records = rec_a + rec_b
    with open(out / "tuning.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(all_records[0].keys()))
        writer.writeheader()
        writer.writerows(all_records)

    plot_tuning(rec_a, out, pid)
    plot_compare(
        waypoints,
        [
            ("PID baseline", "pid", {}),
            ("MPC baseline", "mpc", {"window": 5, "q": 1.0}),
            ("MPC tuned", "mpc", {"window": final["window"], "q": final["q"],
                                   "speed_factor": final["speed_factor"],
                                   "w_threshold": final["w_threshold"]}),
        ],
        out,
    )

    print("\n=== final comparison ===")
    print(f"{'config':<28}{'steps':>7}{'time(s)':>9}{'mean':>8}{'rms':>8}{'max':>8}")
    for name, m in (("PID baseline", pid), ("MPC baseline", base_mpc), ("MPC tuned", final)):
        print(f"{name:<28}{m['steps']:>7}{m['sim_time_s']:>9}{m['mean']:>8}{m['rms']:>8}{m['max']:>8}")

    delta_mean = (pid["mean"] - final["mean"]) / pid["mean"] * 100
    delta_max = (pid["max"] - final["max"]) / pid["max"] * 100
    print(f"\nvs PID: mean {delta_mean:+.1f}%  max {delta_max:+.1f}%")
    print(f"best config: window={final['window']} q={final['q']} "
          f"speed_factor={final['speed_factor']} w_threshold={final['w_threshold']}")
    print(f"artifacts: {out.resolve()}")


if __name__ == "__main__":
    main()
