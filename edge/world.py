import math
import random

# ---- world -------------------------------------------------------------------
WORLD_MIN, WORLD_MAX = -6.0, 6.0          # 12 x 12 m square, closed by walls
WALL_HEIGHT = 0.6

# ---- city blocks: 3 x 3 buildings of 2 x 2 m, separated by 1.5 m streets -----
BLOCK = 2.0
STREET = 1.5
BLOCK_CENTRES = (-3.5, 0.0, 3.5)
STREET_CENTRES = (-5.25, -1.75, 1.75, 5.25)   # centre lines of the streets
_HEIGHTS = (1.2, 0.8, 1.6, 1.0, 1.4, 0.9, 1.5, 1.1, 0.8)   # just for looks

# (name, cx, cy, sx, sy, height)
BUILDINGS = []
for _k, (_cx, _cy) in enumerate((x, y) for y in BLOCK_CENTRES for x in BLOCK_CENTRES):
    BUILDINGS.append((f"Building{_k}", _cx, _cy, BLOCK, BLOCK, _HEIGHTS[_k]))

# ---- robot start and delivery points -----------------------------------------
HUB = (-5.25, -5.25)        # bottom-left intersection
HUB_YAW = 0.0               # facing +x
DELIVERY_POINTS = {         # parcel lockers on the streets
    "A": (5.25, 5.25),
    "B": (1.75, 3.5),
    "C": (5.25, -1.75),
    "D": (-1.75, 5.25),
}

# ---- robot footprint (used to inflate obstacles in the map) -------------------
ROBOT_RADIUS = 0.26         # Pioneer P3DX, half of its ~0.5 m diagonal-ish footprint
SAFETY_MARGIN = 0.09
INFLATION = ROBOT_RADIUS + SAFETY_MARGIN   # 0.35 m

# ---- unknown obstacles (NOT in the planner's map) ------------------------------
N_OBSTACLES = 6
OBSTACLE_SIZE = 0.35        # square side
OBSTACLE_HEIGHT = 0.4       # tall enough for the sonars (~0.2 m high) to see
KEEP_CLEAR = 1.0            # min distance from hub and delivery points
MIN_SPACING = 1.0           # min distance between two obstacles


def in_building(x, y, margin=0.0):
    return any(abs(x - cx) < sx / 2 + margin and abs(y - cy) < sy / 2 + margin
               for _, cx, cy, sx, sy, _ in BUILDINGS)


def sample_obstacles(seed, n=N_OBSTACLES):
    rng = random.Random(seed)
    half = OBSTACLE_SIZE / 2
    lo, hi = WORLD_MIN + half + 0.05, WORLD_MAX - half - 0.05
    keep_clear = [HUB, *DELIVERY_POINTS.values()]
    pts = []
    for _ in range(100_000):
        if len(pts) == n:
            return pts
        x, y = rng.uniform(lo, hi), rng.uniform(lo, hi)
        if in_building(x, y, margin=half + 0.05):
            continue
        if any(math.dist((x, y), p) < KEEP_CLEAR for p in keep_clear):
            continue
        if any(math.dist((x, y), q) < MIN_SPACING for q in pts):
            continue
        pts.append((round(x, 3), round(y, 3)))
    raise RuntimeError("could not place all obstacles; lower N_OBSTACLES or spacing")
