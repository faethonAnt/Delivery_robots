import math

import world
from build_scene import place_obstacles, place_robot_at_hub
from planner import astar, path_length
from robot import wrap_angle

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
MAX_TIME = 180.0      # s
SAME_SPOT = 0.5       # m


class PathFollower:

    def __init__(self, path):
        self.path = path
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


def run_delivery(robot, grid, goal_key, mode="baseline", seed=0, on_tick=None, verbose=True):
    """Run one delivery and return a result dict (also used by the experiment runner)."""
    sim = robot.sim
    goal = world.DELIVERY_POINTS[goal_key]
    obstacles = world.sample_obstacles(seed)
    result = dict(goal=goal_key, mode=mode, seed=seed, success=False, reason="",
                  time=0.0, planned_length=0.0, distance=0.0, collisions=0, contact_time=0.0, stops=0,
                  path=[], trajectory=[], stop_points=[], collision_points=[],
                  obstacles=obstacles)

    place_obstacles(sim, obstacles)
    place_robot_at_hub(sim)

    path = astar(grid, world.HUB, goal)
    if path is None:
        result["reason"] = "no_path"
        return result
    result["path"] = path
    result["planned_length"] = round(path_length(path), 3)
    follower = PathFollower(path)

    try:
        rob, env = _collections(sim)
    except Exception as e:
        print(f"! collision checking disabled ({e})")
        rob = env = None

    robot.start()
    prev = None
    blocked_since = None
    hit_objects = set()   # each object hit counts as one collision
    prev_t = 0.0
    try:
        while True:
            t = robot.time()
            pose = robot.get_pose()
            x, y, yaw = pose
            result["trajectory"].append((round(t, 2), round(x, 3), round(y, 3)))
            if prev:
                result["distance"] += math.dist(prev, (x, y))
            prev = (x, y)

            if math.dist((x, y), goal) < GOAL_TOL:
                result.update(success=True, reason="delivered")
                break
            if t > MAX_TIME:
                result["reason"] = "timeout"
                break

            v, omega = follower.command(x, y, yaw)



            blocked = mode != "blind" and obstacle_ahead(
                robot.sonar_hits(pose, FRONT_SONARS).values(), pose, grid)
            if blocked:
                v = omega = 0.0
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
                    result["contact_time"] += t - prev_t
            prev_t = t

            if on_tick:
                on_tick(t, pose, v, omega, blocked)
            robot.step()
    finally:
        result["time"] = round(robot.time(), 2)
        result["distance"] = round(result["distance"], 3)
        result["contact_time"] = round(result["contact_time"], 2)
        robot.stop()
        if rob is not None:
            sim.destroyCollection(rob)
            sim.destroyCollection(env)
    return result
