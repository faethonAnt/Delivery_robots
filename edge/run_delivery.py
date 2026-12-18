import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import world
from grid_map import GridMap
from navigator import MODES, run_delivery
from robot import Robot
from show_map import draw_map

RUNS = Path(__file__).resolve().parent.parent / "docs" / "runs"


def plot_run(grid, r):
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_map(ax, grid, r["obstacles"])
    if r["learned"]:
        ax.plot(*zip(*r["learned"]), "s", ms=2.5, color="#7a3e00", label="Learned from sonar")
    if r["path"]:
        ax.plot(*zip(*r["path"]), "--", lw=1.2, color="#2c6fbb", label="Planned (A*)")
    for i, p in enumerate(r["replanned_paths"]):
        ax.plot(*zip(*p), ":", lw=1.2, color="#8e44ad", label="Replanned" if i == 0 else None)
    if r["trajectory"]:
        _, xs, ys = zip(*r["trajectory"])
        ax.plot(xs, ys, lw=2, color="#1b7f3b", label="Driven")
    if r["stop_points"]:
        ax.plot(*zip(*r["stop_points"]), "x", ms=12, mew=3, color="#c0392b", label="Stops")
    if r["replan_points"]:
        ax.plot(*zip(*r["replan_points"]), "D", ms=6, color="#8e44ad", label="Replan points")
    if r["collision_points"]:
        ax.plot(*zip(*r["collision_points"]), "o", ms=12, mfc="none", mew=2.5,
                color="#8e44ad", label="Collisions")
    status = "DELIVERED" if r["success"] else f"FAILED ({r['reason']})"
    ax.set_title(f"{r['mode']}  →  {r['goal']}   seed {r['seed']}   {status}\n"
                 f"time {r['time']} s, distance {r['distance']} m, "
                 f"collisions {r['collisions']} ({r['contact_time']} s contact), stops {r['stops']}, "
                 f"replans {r['replans']}", fontsize=10)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), frameon=False)
    fig.tight_layout()
    RUNS.mkdir(parents=True, exist_ok=True)
    out = RUNS / f"{r['mode']}_{r['goal']}_s{r['seed']}.png"
    fig.savefig(out, dpi=110)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goal", default="A", choices=sorted(world.DELIVERY_POINTS))
    ap.add_argument("--mode", default="baseline", choices=MODES)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    grid = GridMap()
    robot = Robot()
    r = run_delivery(robot, grid, args.goal, mode=args.mode, seed=args.seed)

    print("\n--- result ---")
    for k in ("goal", "mode", "seed", "success", "reason", "time",
              "planned_length", "distance", "collisions", "contact_time", "stops",
              "replans", "squeezes"):
        print(f"{k:15s} {r[k]}")
    if r["plan_ms"]:
        print(f"{'A* time':15s} mean {sum(r['plan_ms']) / len(r['plan_ms']):.1f} ms, "
              f"max {max(r['plan_ms']):.1f} ms ({len(r['plan_ms'])} plans)")
    print(f"plot           {plot_run(grid, r)}")


if __name__ == "__main__":
    main()
