from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

import world

SCENE_FILE = Path(__file__).resolve().parent.parent / "scenes" / "delivery_city.ttt"

GROUND_COLOR = [0.30, 0.30, 0.33]     # asphalt
WALL_COLOR = [0.75, 0.75, 0.75]
BUILDING_COLOR = [0.55, 0.62, 0.75]
OBSTACLE_COLOR = [1.00, 0.55, 0.10]   # orange: unknown to the planner

_warned = False


def make_detectable(sim, h):
    global _warned
    try:
        det = getattr(sim, "objectspecialproperty_detectable", None)
        if det is None:
            det = sim.objectspecialproperty_detectable_all
        props = (sim.objectspecialproperty_collidable | sim.objectspecialproperty_measurable
                 | det | sim.objectspecialproperty_renderable)
        sim.setObjectSpecialProperty(h, props)
    except Exception as e:  # API differs between CoppeliaSim versions
        if not _warned:
            print(f"! could not set 'detectable' automatically ({e}).\n"
                  "  Tick Detectable by hand on the orange obstacles if the sonars miss them.")
            _warned = True


def make_box(sim, parent, name, cx, cy, sx, sy, sz, color, z_bottom=0.0):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [sx, sy, sz], 0)
    sim.setObjectAlias(h, name)
    sim.setObjectPosition(h, [cx, cy, z_bottom + sz / 2], sim.handle_world)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
    make_detectable(sim, h)
    sim.setObjectParent(h, parent, True)
    return h


def make_marker(sim, parent, name, x, y, size=0.15):
    h = sim.createDummy(size)
    sim.setObjectAlias(h, name)
    sim.setObjectPosition(h, [x, y, 0.05], sim.handle_world)
    sim.setObjectParent(h, parent, True)
    return h


def place_obstacles(sim, positions):
    for i, (x, y) in enumerate(positions):
        h = sim.getObject(f"/City/Obstacle{i}")
        sim.setObjectPosition(h, [x, y, world.OBSTACLE_HEIGHT / 2], sim.handle_world)


def place_robot_at_hub(sim):
    robot = sim.getObject("/PioneerP3DX")
    _, _, z = sim.getObjectPosition(robot, sim.handle_world)
    sim.setObjectPosition(robot, [world.HUB[0], world.HUB[1], z], sim.handle_world)
    a, b, _ = sim.getObjectOrientation(robot, sim.handle_world)
    sim.setObjectOrientation(robot, [a, b, world.HUB_YAW], sim.handle_world)


def build(sim):
    #remove the prev city, if any
    old = sim.getObject("/City", {"noError": True})
    if old != -1:
        sim.removeObjects(sim.getObjectsInTree(old, sim.handle_all, 0))
        print("removed previous /City")

    #make floor bigger
    floor = sim.getObject("/Floor", {"noError": True})
    if floor != -1:
        try:
            sim.removeModel(floor)
            print("removed default /Floor")
        except Exception as e:
            print(f"! could not remove /Floor ({e}) — delete it by hand in the hierarchy")

    city = sim.createDummy(0.01)
    sim.setObjectAlias(city, "City")

    #ground and boundary walls
    size, lo, hi = world.WORLD_MAX - world.WORLD_MIN, world.WORLD_MIN, world.WORLD_MAX
    make_box(sim, city, "Ground", 0, 0, size + 0.2, size + 0.2, 0.1, GROUND_COLOR, z_bottom=-0.1)
    t, wh = 0.1, world.WALL_HEIGHT
    make_box(sim, city, "WallS", 0, lo - t / 2, size + 2 * t, t, wh, WALL_COLOR)
    make_box(sim, city, "WallN", 0, hi + t / 2, size + 2 * t, t, wh, WALL_COLOR)
    make_box(sim, city, "WallW", lo - t / 2, 0, t, size, wh, WALL_COLOR)
    make_box(sim, city, "WallE", hi + t / 2, 0, t, size, wh, WALL_COLOR)

    #buildings
    for name, cx, cy, sx, sy, height in world.BUILDINGS:
        make_box(sim, city, name, cx, cy, sx, sy, height, BUILDING_COLOR)

    #hub/ delivery-point markers
    make_marker(sim, city, "Hub", *world.HUB, size=0.25)
    for key, (x, y) in world.DELIVERY_POINTS.items():
        make_marker(sim, city, f"Delivery_{key}", x, y)

    #unknown obstacles
    s = world.OBSTACLE_SIZE
    for i in range(world.N_OBSTACLES):
        make_box(sim, city, f"Obstacle{i}", 0, 0, s, s, world.OBSTACLE_HEIGHT, OBSTACLE_COLOR)
    place_obstacles(sim, world.sample_obstacles(seed=0))

    #robot at hub
    place_robot_at_hub(sim)


def main():
    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit("Stop the simulation first, then run this again.")
    build(sim)
    SCENE_FILE.parent.mkdir(parents=True, exist_ok=True)
    sim.saveScene(str(SCENE_FILE))
    print(f"scene saved to {SCENE_FILE}")


if __name__ == "__main__":
    main()
