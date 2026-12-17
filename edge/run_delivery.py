"""Step 3: run one delivery in CoppeliaSim and plot what happened.

Open scenes/delivery_city.ttt, keep the simulation STOPPED, then:

    python run_delivery.py --goal A                 # baseline, obstacles from seed 0
    python run_delivery.py --goal B --seed 3
    python run_delivery.py --goal A --mode blind    # no stop rule: should collide

Saves a picture of the run to docs/runs/<mode>_<goal>_s<seed>.png
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import world
from grid_map import GridMap
from navigator import run_delivery
from robot import Robot
from show_map import draw_map

RUNS = Path(__file__).resolve().parent.parent / "docs" / "runs"


def plot_run(grid, r):
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_map(ax, grid, r["obstacles"])
    if r["path"]:
        ax.plot(*zip(*r["path"]), "--", lw=1.2, color="#2c6fbb", label="Planned (A*)")
    if r["trajectory"]:
        _, xs, ys = zip(*r["trajectory"])
        ax.plot(xs, ys, lw=2, color="#1b7f3b", label="Driven")
    if r["stop_points"]:
        ax.plot(*zip(*r["stop_points"]), "x", ms=12, mew=3, color="#c0392b", label="Stops")
    if r["collision_points"]:
        ax.plot(*zip(*r["collision_points"]), "o", ms=12, mfc="none", mew=2.5,
                color="#8e44ad", label="Collisions")
    status = "DELIVERED" if r["success"] else f"FAILED ({r['reason']})"
    ax.set_title(f"{r['mode']}  →  {r['goal']}   seed {r['seed']}   {status}\n"
                 f"time {r['time']} s, distance {r['distance']} m, "
                 f"collisions {r['collisions']} ({r['contact_time']} s contact), stops {r['stops']}", fontsize=10)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), frameon=False)
    fig.tight_layout()
    RUNS.mkdir(parents=True, exist_ok=True)
    out = RUNS / f"{r['mode']}_{r['goal']}_s{r['seed']}.png"
    fig.savefig(out, dpi=110)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goal", default="A", choices=sorted(world.DELIVERY_POINTS))
    ap.add_argument("--mode", default="baseline", choices=["baseline", "blind"])
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    grid = GridMap()
    robot = Robot()
    r = run_delivery(robot, grid, args.goal, mode=args.mode, seed=args.seed)

    print("\n--- result ---")
    for k in ("goal", "mode", "seed", "success", "reason", "time",
              "planned_length", "distance", "collisions", "contact_time", "stops"):
        print(f"{k:15s} {r[k]}")
    print(f"plot           {plot_run(grid, r)}")


if __name__ == "__main__":
    main()
