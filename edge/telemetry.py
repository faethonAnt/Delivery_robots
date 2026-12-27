import time

TELEMETRY_PERIOD = 1.0      # s (sim time)

# event -> (flag, value)
FLAG_EVENTS = {
    "battery_low": ("alarm_battery_low", True),
    "battery_critical": ("alarm_battery_critical", True),
    "motor_overheat": ("alarm_motor_overheat", True),
    "motor_temp_normal": ("alarm_motor_overheat", False),
    "robot_stuck": ("alarm_robot_stuck", True),
    "robot_moving": ("alarm_robot_stuck", False),
}


class TelemetryPublisher:
    def __init__(self, link, realtime=False):
        self.link = link
        self.realtime = realtime
        self.flags = {flag: False for flag, _ in FLAG_EVENTS.values()}
        self._next = 0.0
        self._wall_start = None
        self.last_state = None

    def start(self, mode, goal, seed):
        self.link.publish_attributes(dict(mode=mode, goal=goal, seed=seed))
        self.link.publish_telemetry(dict(self.flags, status="STARTING", event="start"))

    def on_tick(self, state):
        self.last_state = state
        if self.realtime:
            if self._wall_start is None:
                self._wall_start = time.monotonic() - state["t"]
            lag = self._wall_start + state["t"] - time.monotonic()
            if lag > 0:
                time.sleep(lag)
        if state["t"] >= self._next:
            self._next = state["t"] + TELEMETRY_PERIOD
            self.link.publish_telemetry(dict(
                sim_t=state["t"], x=state["x"], y=state["y"], yaw=state["yaw"],
                speed=state["v"], status=state["status"], goal=state["goal"],
                battery=state["battery"], motor_temp=state["motor_temp"]))

    def on_event(self, ev):
        ts = int(time.time() * 1000)
        values = dict(event=ev["type"], event_value=ev["value"], event_sim_t=ev["t"],
                      event_ts=ts)
        if ev["type"] in FLAG_EVENTS:
            flag, on = FLAG_EVENTS[ev["type"]]
            self.flags[flag] = on
            values[flag] = on
        self.link.publish_telemetry(values, ts)

    def finish(self, result):
        self.link.publish_telemetry(dict(
            status="DELIVERED" if result["success"] else result["reason"].upper(),
            event="finished", result=result["reason"], duration=result["time"],
            distance=result["distance"], collisions=result["collisions"],
            replans=result["replans"]))
