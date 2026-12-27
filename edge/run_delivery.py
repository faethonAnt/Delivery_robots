import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import health
import settings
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
    status = "DELIVERED" if r["success"] else f"NOT DELIVERED ({r['reason']})"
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


EVENT_COLORS = {"battery_low": "#e67e22", "battery_critical": "#c0392b",
                "motor_overheat": "#c0392b", "motor_temp_normal": "#27ae60",
                "thermal_pause": "#8e44ad", "thermal_resume": "#27ae60",
                "robot_stuck": "#7f8c8d", "robot_moving": "#27ae60",
                "return_to_hub": "#2c6fbb", "delivered": "#1b7f3b", "arrived_at_hub": "#2c6fbb"}


def plot_health(r, out):
    if not r["health"]:
        return None
    t, bat, temp = zip(*r["health"])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
    a1.plot(t, bat, color="#2c6fbb")
    a1.axhline(health.BATTERY_LOW, ls="--", lw=1, color="#e67e22", label="low")
    a1.axhline(health.BATTERY_CRITICAL, ls="--", lw=1, color="#c0392b", label="critical")
    a1.set_ylabel("battery [%]")
    a1.legend(loc="upper right", frameon=False)
    a2.plot(t, temp, color="#c0392b")
    a2.axhline(health.TEMP_ALARM, ls="--", lw=1, color="#e67e22", label="alarm")
    a2.axhline(health.TEMP_STOP, ls="--", lw=1, color="#c0392b", label="thermal stop")
    a2.set_ylabel("motor temp [°C]")
    a2.set_xlabel("simulation time [s]")
    a2.legend(loc="upper left", frameon=False)
    for ev in r["events"]:
        for ax in (a1, a2):
            ax.axvline(ev["t"], lw=1, alpha=0.6, color=EVENT_COLORS.get(ev["type"], "k"))
        a1.annotate(ev["type"], (ev["t"], a1.get_ylim()[1]), rotation=90, fontsize=7,
                    va="top", ha="right", color=EVENT_COLORS.get(ev["type"], "k"))
    a1.set_title(f"{r['mode']} → {r['goal']}  seed {r['seed']}: {r['reason']}", fontsize=10)
    fig.tight_layout()
    path = out.with_name(out.stem + "_health.png")
    fig.savefig(path, dpi=110)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goal", default="A", choices=sorted(world.DELIVERY_POINTS))
    ap.add_argument("--mode", default="baseline", choices=MODES)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--battery", type=float, default=100.0, help="starting charge in %%")
    ap.add_argument("--motor-fault-at", type=float, default=None,
                    help="sim time (s) at which a motor fault starts")
    ap.add_argument("--battery-fault-at", type=float, default=None,
                    help="sim time (s) at which the battery suddenly loses 20 points")
    ap.add_argument("--tb", action="store_true",
                    help="send telemetry to ThingsBoard over MQTT")
    ap.add_argument("--realtime", action="store_true",
                    help="run at real-time speed (with --tb)")
    args = ap.parse_args()

    grid = GridMap()
    robot = Robot()
    hooks, link, pub = {}, None, None
    if args.tb:
        from mqtt_link import TBLink
        from telemetry import TelemetryPublisher
        link = TBLink(**settings.tb_mqtt()).connect()
        pub = TelemetryPublisher(link, realtime=args.realtime)
        pub.start(args.mode, args.goal, args.seed)
        hooks = dict(on_tick=pub.on_tick, on_event=pub.on_event, commands=link.poll_commands)
    try:
        r = run_delivery(robot, grid, args.goal, mode=args.mode, seed=args.seed,
                         battery=args.battery, motor_fault_at=args.motor_fault_at,
                         battery_fault_at=args.battery_fault_at, **hooks)
    finally:
        if link:
            if "r" in locals():
                pub.finish(r)
            import time
            time.sleep(1.0)                 # wait for the last PUBACKs
            link.close()

    print("\n--- result ---")
    for k in ("goal", "mode", "seed", "success", "reason", "time",
              "planned_length", "distance", "collisions", "contact_time", "stops",
              "replans", "squeezes", "battery_start", "battery_end", "max_motor_temp",
              "thermal_pauses"):
        print(f"{k:15s} {r[k]}")
    if r["plan_ms"]:
        print(f"{'A* time':15s} mean {sum(r['plan_ms']) / len(r['plan_ms']):.1f} ms, "
              f"max {max(r['plan_ms']):.1f} ms ({len(r['plan_ms'])} plans)")
    print(f"{'events':15s} " + (", ".join(f"{e['type']}@{e['t']}s" for e in r["events"]) or "-"))
    out = plot_run(grid, r)
    print(f"plot           {out}")
    if link:
        print(f"{'MQTT':15s} {link.stats['published']} messages sent, "
              f"{link.stats['acked']} acknowledged, {link.stats['commands']} commands received")
    print(f"health plot    {plot_health(r, out)}")


if __name__ == "__main__":
    main()
