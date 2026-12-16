import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROBOT_PATH = "/PioneerP3DX"
WHEEL_RADIUS = 0.0975   # m, Pioneer P3DX
WHEEL_BASE = 0.331      # m, distance between the wheels
N_SONARS = 16
FRONT_SONARS = (3, 4)   # the two sensors facing straight ahead


class Robot:
    def __init__(self, host="localhost", port=23000):
        self.client = RemoteAPIClient(host=host, port=port)
        self.sim = self.client.require("sim")
        sim = self.sim
        self.body = sim.getObject(ROBOT_PATH)
        self.left = sim.getObject(f"{ROBOT_PATH}/leftMotor")
        self.right = sim.getObject(f"{ROBOT_PATH}/rightMotor")
        self.sonars = [
            sim.getObject(f"{ROBOT_PATH}/ultrasonicSensor[{i}]") for i in range(N_SONARS)
        ]
        self._sonar_rel = [sim.getObjectMatrix(h, self.body) for h in self.sonars]

    # ---- simulation control ----
    def start(self):
        #stepping mode
        self.sim.setStepping(True)
        self.sim.startSimulation()

    def step(self):
        self.sim.step()

    def stop(self):
        self.set_wheels(0, 0)
        self.sim.stopSimulation()

    def time(self):
        return self.sim.getSimulationTime()

    # ---- sensing ----
    def get_pose(self):

        x, y, _ = self.sim.getObjectPosition(self.body, self.sim.handle_world)
        _, _, yaw = self.sim.getObjectOrientation(self.body, self.sim.handle_world)
        return x, y, yaw

    def read_sonars(self):
        out = []
        for h in self.sonars:
            res, dist, *_ = self.sim.readProximitySensor(h)
            out.append(dist if res else None)
        return out

    def sonar_hits(self, pose, indices=range(N_SONARS)):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        hits = {}
        for i in indices:
            res, dist, point, *_ = self.sim.readProximitySensor(self.sonars[i])
            if not res:
                hits[i] = None
                continue
            m = self._sonar_rel[i]          # 3x4 matrix, row-major
            px, py, pz = point
            bx = m[0] * px + m[1] * py + m[2] * pz + m[3]
            by = m[4] * px + m[5] * py + m[6] * pz + m[7]
            hits[i] = (dist, x + c * bx - s * by, y + s * bx + c * by)
        return hits

    def front_distance(self):
        d = [x for x in (self.read_sonars()[i] for i in FRONT_SONARS) if x is not None]
        return min(d) if d else None

    # ---- actuation ----
    def set_wheels(self, w_left, w_right):
        self.sim.setJointTargetVelocity(self.left, w_left)
        self.sim.setJointTargetVelocity(self.right, w_right)

    def drive(self, v, omega):
        w_l = (v - omega * WHEEL_BASE / 2) / WHEEL_RADIUS
        w_r = (v + omega * WHEEL_BASE / 2) / WHEEL_RADIUS
        self.set_wheels(w_l, w_r)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
