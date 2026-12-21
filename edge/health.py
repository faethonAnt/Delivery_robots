import collections
import math
import random

AMBIENT = 25.0              # °C

# ---- battery (%) ----------
IDLE_DRAIN = 0.01           # %/s
MOVE_DRAIN = 0.06           # %/s
TURN_DRAIN = 0.02           # %/s
BATTERY_LOW = 25.0          # %
BATTERY_CRITICAL = 15.0     # %  enough to get to hub
BATTERY_NOISE = 0.1         # %
BATTERY_FAULT_DROP = 20.0   # %

# ---- motor temperature (°C) ----------
TAU = 30.0                  # s
HEAT_GAIN = 30.0            # °C
STALL_LOAD = 3.0
FAULT_FACTOR = 3.0
TEMP_ALARM = 80.0           # °C
TEMP_CLEAR = 70.0           # °C
TEMP_STOP = 90.0            # °C
TEMP_RESUME = 65.0          # °C
TEMP_NOISE = 0.3            # °C

# ---- stuck detection ----------
STUCK_WINDOW = 10.0         # s
STUCK_DIST = 0.10           # m
UNSTUCK_DIST = 0.30         # m


class Health:
    def __init__(self, battery=100.0, motor_fault_at=None, battery_fault_at=None,
                 seed=0, v_max=0.35, w_max=1.2):
        self.true_battery = battery
        self.battery_fault_at = battery_fault_at
        self.true_temp = AMBIENT + 5.0
        self.motor_fault_at = motor_fault_at
        self.v_max, self.w_max = v_max, w_max
        self.rng = random.Random(seed + 1000)
        self.battery = battery
        self.motor_temp = self.true_temp
        self.max_temp = self.true_temp
        self._history = collections.deque()
        self._odometer = 0.0
        self._last_xy = None
        self._flags = set()
        self._stuck_at = None

    def drain_per_meter(self):
        return (IDLE_DRAIN + MOVE_DRAIN) / self.v_max

    def update(self, t, dt, v_cmd, omega_cmd, speed, x, y, expect_motion):
        # ---- true values ----------
        vf = min(abs(v_cmd) / self.v_max, 1.0)
        wf = min(abs(omega_cmd) / self.w_max, 1.0)
        self.true_battery = max(0.0, self.true_battery
                                - dt * (IDLE_DRAIN + MOVE_DRAIN * vf + TURN_DRAIN * wf))
        if self.battery_fault_at is not None and t >= self.battery_fault_at:
            self.true_battery = max(0.0, self.true_battery - BATTERY_FAULT_DROP)
            self.battery_fault_at = None
        stalled = v_cmd > 0.05 and speed < 0.02
        load = max(vf, 0.5 * wf) + (STALL_LOAD if stalled else 0.0)
        if self.motor_fault_at is not None and t >= self.motor_fault_at:
            load *= FAULT_FACTOR
        self.true_temp += dt * (HEAT_GAIN * load - (self.true_temp - AMBIENT)) / TAU
        self.max_temp = max(self.max_temp, self.true_temp)

        # ---- sensor readings ----------
        self.battery = max(0.0, self.true_battery + self.rng.gauss(0, BATTERY_NOISE))
        self.motor_temp = self.true_temp + self.rng.gauss(0, TEMP_NOISE)

        # ---- events ----------
        events = []

        def raise_once(name, value, condition):
            if condition and name not in self._flags:
                self._flags.add(name)
                events.append(dict(t=round(t, 2), type=name, value=round(value, 2)))

        raise_once("battery_low", self.battery, self.battery < BATTERY_LOW)
        raise_once("battery_critical", self.battery, self.battery < BATTERY_CRITICAL)

        if self.motor_temp > TEMP_ALARM:
            raise_once("motor_overheat", self.motor_temp, True)
        elif "motor_overheat" in self._flags and self.motor_temp < TEMP_CLEAR:
            self._flags.discard("motor_overheat")
            events.append(dict(t=round(t, 2), type="motor_temp_normal",
                               value=round(self.motor_temp, 2)))

        # stuck = barely moved in STUCK_WINDOW while it should be moving
        if self._last_xy is not None:
            self._odometer += math.dist(self._last_xy, (x, y))
        self._last_xy = (x, y)
        if not expect_motion:
            self._history.clear()
        else:
            self._history.append((t, self._odometer))
            while self._history and t - self._history[0][0] > STUCK_WINDOW:
                self._history.popleft()
            t0, odo0 = self._history[0]
            if (self._stuck_at is None and t - t0 >= STUCK_WINDOW - 0.1
                    and self._odometer - odo0 < STUCK_DIST):
                self._stuck_at = self._odometer
                events.append(dict(t=round(t, 2), type="robot_stuck", value=0.0))
        if self._stuck_at is not None and self._odometer - self._stuck_at > UNSTUCK_DIST:
            self._stuck_at = None
            events.append(dict(t=round(t, 2), type="robot_moving", value=0.0))
        return events
