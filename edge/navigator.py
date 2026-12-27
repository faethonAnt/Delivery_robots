import math
import time

import world
from health import BATTERY_CRITICAL, TEMP_RESUME, TEMP_STOP, Health
from build_scene import place_obstacles, place_robot_at_hub
from planner import astar, path_length
from robot import wrap_angle

MODES = ("baseline", "improved", "blind")

# ---- controller -----------------
V_MAX = 0.35          # m/s
W_MAX = 1.2           # rad/s
K_HEADING = 1.8       # turn-rate gain
LOOKAHEAD = 0.5       # m
TURN_IN_PLACE = 0.8   # rad / rotate without driving
GOAL_TOL = 0.2        # m

# ---- safety ----------
FRONT_SONARS = (1, 2, 3, 4, 5, 6)
STOP_AHEAD = 0.50     # m
CORRIDOR = 0.30       # m
BLOCK_TIMEOUT = 15.0  # s
MAX_TIME = 240.0      # s
SAME_SPOT = 0.5       # m

# ---- health decisions ----------
ENERGY_CHECK_INTERVAL = 2.0   # s
ENERGY_MARGIN = 1.2

# ---- replanning (improved mode) ----------
MAP_SONARS = range(8)       # front half
MAP_RANGE = 1.0             # m
MARK_RADIUS = 0.10          # m
CHECK_AHEAD = 30            # path points = 3 m
IGNORE_NEAR = 0.35          # m
REPLAN_INTERVAL = 0.5       # s


class PathFollower:

    def __init__(self, path, tight=False):
        self.path = path
        self.tight = tight
        self.idx = 0

    def command(self, x, y, yaw):
        p = self.path
        window = range(self.idx, min(len(p), self.idx + 40))
        self.idx = min(window, key=lambda i: (p[i][0] - x) ** 2 + (p[i][1] - y) ** 2)
        j = self.idx
        while j < len(p) - 1 and math.dist((x, y), p[j]) < LOOKAHEAD:
            j += 1
        tx, ty = p[j]
        err = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
        omega = max(-W_MAX, min(W_MAX, K_HEADING * err))
        if abs(err) > TURN_IN_PLACE:
            v = 0.0
        else:
            v = V_MAX * math.cos(err)
            v = min(v, 0.5 * math.dist((x, y), p[-1]) + 0.05)   # slow down at the goal
        return v, omega

    def blocked_ahead(self, x, y, grid):
        for q in self.path[self.idx:self.idx + CHECK_AHEAD]:
            if math.dist(q, (x, y)) > IGNORE_NEAR and not grid.is_free_world(*q, self.tight):
                return True
        return False


def obstacle_ahead(hits, pose, grid):
    """True if any unknown echo lies in the rectangle in front of the robot."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    for hit in hits:
        if hit is None:
            continue
        _, hx, hy = hit
        if grid.is_known_obstacle(hx, hy):
            continue                       #building or wall already known
        fwd = c * (hx - x) + s * (hy - y)
        side = -s * (hx - x) + c * (hy - y)
        if 0 < fwd < STOP_AHEAD and abs(side) < CORRIDOR:
            return True
    return False


def learn_obstacles(hits, grid):
    changed = False
    for hit in hits:
        if hit and hit[0] < MAP_RANGE and not grid.is_known_obstacle(hit[1], hit[2]):
            changed |= grid.mark_obstacle(hit[1], hit[2], MARK_RADIUS)
    if changed:
        grid.refresh()
    return changed


def _collections(sim):
    """Collision check: robot vs. everything in the city except the ground."""
    rob = sim.createCollection(0)
    sim.addItemToCollection(rob, sim.handle_tree, sim.getObject("/PioneerP3DX"), 0)
    env = sim.createCollection(0)
    sim.addItemToCollection(env, sim.handle_tree, sim.getObject("/City"), 0)
    sim.addItemToCollection(env, sim.handle_single, sim.getObject("/City/Ground"), 1)
    return rob, env


def _collision(sim, rob, env):
    r = sim.checkCollision(rob, env)
    if not isinstance(r, (list, tuple)):
        return r > 0, None
    handles = r[1] if len(r) > 1 and r[1] else None
    return r[0] > 0, (handles[1] if handles and len(handles) > 1 else None)


def _plan(grid, start, goal, result, allow_squeeze=False):
    t0 = time.perf_counter()
    tight = False
    path = astar(grid, start, goal)
    if path is None and allow_squeeze:
        tight = True
        path = astar(grid, start, goal, tight=True)
        if path is not None:
            result["squeezes"] += 1
    result["plan_ms"].append(round((time.perf_counter() - t0) * 1000, 1))
    return path, tight


def run_delivery(robot, grid, goal_key, mode="baseline", seed=0, battery=100.0,
                 motor_fault_at=None, battery_fault_at=None, on_tick=None, on_event=None,
                 commands=None, verbose=True):
    assert mode in MODES, mode
    sim = robot.sim
    goal = world.DELIVERY_POINTS[goal_key]
    obstacles = world.sample_obstacles(seed)
    grid = grid.copy()          # own map per run
    health = Health(battery=battery, motor_fault_at=motor_fault_at,
                    battery_fault_at=battery_fault_at, seed=seed,
                    v_max=V_MAX, w_max=W_MAX)
    result = dict(goal=goal_key, mode=mode, seed=seed, success=False, reason="",
                  time=0.0, planned_length=0.0, distance=0.0, collisions=0, contact_time=0.0,
                  stops=0, replans=0, squeezes=0, plan_ms=[],
                  battery_start=battery, battery_end=battery, max_motor_temp=0.0,
                  thermal_pauses=0, events=[], health=[],
                  path=[], replanned_paths=[], trajectory=[], stop_points=[],
                  replan_points=[], collision_points=[], learned=[], obstacles=obstacles)

    def log_event(t, kind, value=0.0, **extra):
        ev = dict(t=round(t, 2), type=kind, value=round(value, 2), **extra)
        result["events"].append(ev)
        if on_event:
            on_event(ev)
        if verbose:
            more = "".join(f", {k}={v}" for k, v in extra.items())
            print(f"t={t:6.2f}s  EVENT {kind} ({value:.1f}{more})")

    place_obstacles(sim, obstacles)
    place_robot_at_hub(sim)

    path, _ = _plan(grid, world.HUB, goal, result)
    if path is None:
        result["reason"] = "no_path"
        return result
    result["path"] = path
    result["planned_length"] = round(path_length(path), 3)
    follower = PathFollower(path)
    home = astar(grid, goal, world.HUB)
    return_length = path_length(home) if home else result["planned_length"]

    try:
        rob, env = _collections(sim)
    except Exception as e:
        print(f"! collision checking disabled ({e})")
        rob = env = None

    mission, target = "deliver", goal
    cooling = False
    paused = False
    robot.start()
    prev = None
    blocked_since = None
    last_replan = -math.inf
    last_energy_check = -math.inf
    waiting = False
    hit_objects = set()   # each object hit counts as one collision
    prev_t = 0.0
    v = omega = 0.0
    try:
        while True:
            t = robot.time()
            pose = robot.get_pose()
            x, y, yaw = pose
            dt = t - prev_t
            step_dist = math.dist(prev, (x, y)) if prev else 0.0
            speed = step_dist / dt if dt > 0 else 0.0
            result["trajectory"].append((round(t, 2), round(x, 3), round(y, 3)))
            result["distance"] += step_dist
            prev = (x, y)

            if math.dist((x, y), target) < GOAL_TOL:
                if mission == "deliver":
                    result.update(success=True, reason="delivered")
                    log_event(t, "delivered")
                else:
                    result["reason"] = "returned_to_hub"
                    log_event(t, "arrived_at_hub")
                break
            if t > MAX_TIME:
                result["reason"] = "timeout"
                break

            # operator commands from the cloud
            for cmd in (commands() if commands else []):
                method = cmd.get("method")
                if method == "pause" and not paused:
                    paused = True
                    log_event(t, "operator_pause")
                elif method == "resume" and paused:
                    paused = False
                    log_event(t, "operator_resume")
                elif method == "return_to_hub" and mission == "deliver":
                    home, tight = _plan(grid, (x, y), world.HUB, result,
                                        allow_squeeze=(mode == "improved"))
                    if home:
                        mission, target = "return", world.HUB
                        follower = PathFollower(home, tight)
                        result["replanned_paths"].append(home)
                        log_event(t, "return_to_hub", health.battery, reason="operator command")
                elif verbose:
                    print(f"t={t:6.2f}s  ignored command {method!r}")

            for ev in health.update(t, dt, v, omega, speed, x, y,
                                    expect_motion=not (cooling or paused)):
                log_event(ev["t"], ev["type"], ev["value"])
            result["health"].append((round(t, 2), round(health.battery, 2),
                                     round(health.motor_temp, 2)))
            if health.true_battery <= 0:
                result["reason"] = "battery_empty"
                log_event(t, "battery_empty")
                break

            # return to hub if the battery can't cover the rest + the way back
            if mission == "deliver" and t - last_energy_check >= ENERGY_CHECK_INTERVAL:
                last_energy_check = t
                remaining = path_length(follower.path[follower.idx:]) + return_length
                needed = remaining * health.drain_per_meter() * ENERGY_MARGIN
                if health.battery - needed < BATTERY_CRITICAL:
                    home, tight = _plan(grid, (x, y), world.HUB, result,
                                        allow_squeeze=(mode == "improved"))
                    if home:
                        mission, target = "return", world.HUB
                        follower = PathFollower(home, tight)
                        result["replanned_paths"].append(home)
                        log_event(t, "return_to_hub", health.battery,
                                  reason="not enough battery to deliver and get back",
                                  needed=round(needed, 1))

            # thermal protection
            if not cooling and health.motor_temp >= TEMP_STOP:
                cooling = True
                result["thermal_pauses"] += 1
                log_event(t, "thermal_pause", health.motor_temp)
            elif cooling and health.motor_temp <= TEMP_RESUME:
                cooling = False
                log_event(t, "thermal_resume", health.motor_temp)

            if mode == "improved":
                hits = robot.sonar_hits(pose, MAP_SONARS)
                map_changed = learn_obstacles(hits.values(), grid)
                front = [hits[i] for i in FRONT_SONARS]
            else:
                map_changed = False
                front = [] if mode == "blind" else robot.sonar_hits(pose, FRONT_SONARS).values()

            blocked = obstacle_ahead(front, pose, grid)

            if (mode == "improved" and (blocked or map_changed)
                    and t - last_replan >= REPLAN_INTERVAL
                    and (blocked or follower.blocked_ahead(x, y, grid))):
                last_replan = t
                new_path, tight = _plan(grid, (x, y), target, result, allow_squeeze=True)
                if new_path:
                    waiting = False
                    follower = PathFollower(new_path, tight)
                    result["replans"] += 1
                    result["replanned_paths"].append(new_path)
                    result["replan_points"].append((round(x, 3), round(y, 3)))
                    if verbose:
                        print(f"t={t:6.2f}s  REPLAN #{result['replans']} at ({x:.2f}, {y:.2f}), "
                              f"new route {path_length(new_path):.1f} m{' (squeeze)' if tight else ''}, "
                              f"A* {result['plan_ms'][-1]} ms")
                elif not waiting:
                    waiting = True
                    if verbose:
                        print(f"t={t:6.2f}s  no route around the obstacle, waiting")

            v, omega = follower.command(x, y, yaw)
            if cooling or paused:
                v = omega = 0.0
                blocked_since = None
            elif blocked:
                v = 0.0
                if mode != "improved":
                    omega = 0.0   # improved may turn towards the new route
                if blocked_since is None:
                    blocked_since = t
                    result["stops"] += 1
                    result["stop_points"].append((round(x, 3), round(y, 3)))
                    if verbose:
                        print(f"t={t:6.2f}s  STOP: unknown obstacle ahead at ({x:.2f}, {y:.2f})")
                elif t - blocked_since > BLOCK_TIMEOUT:
                    result["reason"] = "blocked"
                    break
            else:
                blocked_since = None

            robot.drive(v, omega)

            if rob is not None:
                touching, obj = _collision(sim, rob, env)
                if touching:
                    if obj is not None:
                        new_hit = obj not in hit_objects
                        hit_objects.add(obj)
                    else:
                        new_hit = all(math.dist((x, y), p) > SAME_SPOT
                                      for p in result["collision_points"])
                    if new_hit:
                        result["collisions"] += 1
                        result["collision_points"].append((round(x, 3), round(y, 3)))
                        if verbose:
                            name = sim.getObjectAlias(obj) if obj is not None else "?"
                            print(f"t={t:6.2f}s  COLLISION with {name} at ({x:.2f}, {y:.2f})")
                    result["contact_time"] += dt
            prev_t = t

            if on_tick:
                status = ("PAUSED" if paused else "COOLING" if cooling else "BLOCKED" if blocked
                          else "DELIVERING" if mission == "deliver" else "RETURNING")
                on_tick(dict(t=round(t, 2), x=round(x, 3), y=round(y, 3), yaw=round(yaw, 3),
                             v=round(v, 3), omega=round(omega, 3), status=status,
                             goal=goal_key, battery=round(health.battery, 2),
                             motor_temp=round(health.motor_temp, 2)))
            robot.step()
    finally:
        result["time"] = round(robot.time(), 2)
        result["distance"] = round(result["distance"], 3)
        result["contact_time"] = round(result["contact_time"], 2)
        result["battery_end"] = round(health.battery, 2)
        result["max_motor_temp"] = round(health.max_temp, 1)
        result["learned"] = grid.learned_points()
        robot.stop()
        if rob is not None:
            sim.destroyCollection(rob)
            sim.destroyCollection(env)
    return result
