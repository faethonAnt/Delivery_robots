import json
import queue
import threading
import time

import paho.mqtt.client as mqtt

TELEMETRY = "v1/devices/me/telemetry"
ATTRIBUTES = "v1/devices/me/attributes"
RPC_REQUEST = "v1/devices/me/rpc/request/+"
RPC_RESPONSE = "v1/devices/me/rpc/response/"


class TBLink:
    def __init__(self, host, port, token, ca=None, client_id="robot-01", verbose=True):
        if not token:
            raise SystemExit("No device token: run tools/tb_setup.py or set TB_TOKEN in .env")
        self.host, self.port, self.verbose = host, port, verbose
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.client.username_pw_set(token)
        if ca:
            self.client.tls_set(ca_certs=ca)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self.client.on_publish = self._on_publish
        self.connected = threading.Event()
        self._commands = queue.Queue()
        self.stats = dict(published=0, acked=0, commands=0)
        self.tls = bool(ca)
        self._closing = False

    # ---- connection ----------
    def connect(self, timeout=10.0):
        self.client.connect(self.host, self.port, keepalive=30)
        self.client.loop_start()
        if not self.connected.wait(timeout):
            self.close()
            raise SystemExit(f"Could not connect to ThingsBoard MQTT at {self.host}:{self.port}")
        return self

    def close(self):
        self._closing = True
        self.client.disconnect()
        self.client.loop_stop()

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            print(f"! MQTT connection refused: {reason_code} (wrong token?)")
            return
        client.subscribe(RPC_REQUEST, qos=1)
        self.connected.set()
        if self.verbose:
            print(f"MQTT connected to {self.host}:{self.port} ({'TLS' if self.tls else 'no TLS'})")

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        self.connected.clear()
        if self.verbose and not self._closing:
            print(f"! MQTT disconnected ({reason_code})")

    # ---- robot -> cloud ----------
    def publish_telemetry(self, values, ts_ms=None):
        payload = {"ts": ts_ms or int(time.time() * 1000), "values": values}
        return self._publish(TELEMETRY, payload)

    def publish_attributes(self, values):
        return self._publish(ATTRIBUTES, values)

    def _publish(self, topic, payload):
        info = self.client.publish(topic, json.dumps(payload), qos=1)
        self.stats["published"] += 1
        return info

    def _on_publish(self, client, userdata, mid, reason_code, properties):
        self.stats["acked"] += 1                      # PUBACK (QoS 1)

    # ---- cloud -> robot (commands) ----------
    def _on_message(self, client, userdata, msg):
        if not msg.topic.startswith("v1/devices/me/rpc/request/"):
            return
        req_id = msg.topic.rsplit("/", 1)[-1]
        try:
            body = json.loads(msg.payload)
        except ValueError:
            body = {}
        method = body.get("method", "")
        self.stats["commands"] += 1
        self._commands.put(dict(id=req_id, method=method, params=body.get("params"),
                                received_ms=int(time.time() * 1000)))
        self.stats["published"] += 1
        client.publish(RPC_RESPONSE + req_id,
                       json.dumps({"accepted": method in ("pause", "resume", "return_to_hub"),
                                   "method": method}), qos=1)

    def poll_commands(self):
        out = []
        while True:
            try:
                out.append(self._commands.get_nowait())
            except queue.Empty:
                return out
