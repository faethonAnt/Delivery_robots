"""Draw the planner's map (no CoppeliaSim needed) and save it to docs/map.png.

    python edge/show_map.py            # obstacles from seed 0, A* routes to A-D
    python edge/show_map.py --seed 7   # another random layout
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

import world
from grid_map import GridMap
from planner import astar

DOCS = Path(__file__).resolve().parent.parent / "docs"


def draw_map(ax, grid, obstacles):
    # 0 = free, 1 = inflated margin, 2 = building / wall
    img = grid.inflated.astype(int) + grid.static_occ.astype(int)
    cmap = ListedColormap(["#f4f4f2", "#d9dde6", "#5b6b8c"])
    ext = [world.WORLD_MIN, world.WORLD_MAX, world.WORLD_MIN, world.WORLD_MAX]
    ax.imshow(img, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=2)

    ax.plot(*world.HUB, "s", ms=12, color="#1b7f3b", label="Hub (start)")
    for key, (x, y) in world.DELIVERY_POINTS.items():
        ax.plot(x, y, "*", ms=16, color="#c0392b")
        ax.annotate(key, (x, y), xytext=(6, 6), textcoords="offset points", fontweight="bold")
    ax.plot([], [], "*", ms=12, color="#c0392b", label="Delivery points")

    s = world.OBSTACLE_SIZE
    for i, (x, y) in enumerate(obstacles):
        ax.add_patch(plt.Rectangle((x - s / 2, y - s / 2), s, s, color="#f28c1a",
                                   label="Unknown obstacles" if i == 0 else None))
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    g = GridMap()
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_map(ax, g, world.sample_obstacles(args.seed))
    for i, goal in enumerate(world.DELIVERY_POINTS.values()):
        path = astar(g, world.HUB, goal)
        ax.plot(*zip(*path), "--", lw=1.2, color="#2c6fbb",
                label="A* routes (static map)" if i == 0 else None)
    ax.set_title(f"Planner map: {g.n}x{g.n} cells @ {g.res} m, "
                 f"inflation {g.inflate_cells * g.res:.2f} m\n"
                 f"(orange obstacles: seed {args.seed}, not known to the planner)", fontsize=10)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), frameon=False)
    fig.tight_layout()
    DOCS.mkdir(parents=True, exist_ok=True)
    fig.savefig(DOCS / "map.png", dpi=130)
    print(f"saved {DOCS / 'map.png'}")


if __name__ == "__main__":
    main()
