import sys
from pathlib import Path

import requests

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "edge"))
import settings  # noqa: E402


class TB:
    def __init__(self, url=None, user=None, password=None):
        cfg = settings.tb_rest()
        self.url = (url or cfg["url"]).rstrip("/")
        try:
            r = requests.post(f"{self.url}/api/auth/login", timeout=10,
                              json={"username": user or cfg["user"],
                                    "password": password or cfg["password"]})
        except requests.ConnectionError:
            raise SystemExit(f"ThingsBoard is not reachable at {self.url} "
                             "(is `docker compose up -d` running? it needs ~1 min to start)")
        if r.status_code != 200:
            raise SystemExit(f"Login failed ({r.status_code}): {r.text[:200]}")
        self.headers = {"X-Authorization": f"Bearer {r.json()['token']}"}

    def get(self, path, **params):
        return requests.get(f"{self.url}{path}", headers=self.headers, params=params, timeout=10)

    def post(self, path, body, timeout=10):
        return requests.post(f"{self.url}{path}", headers=self.headers, json=body,
                             timeout=timeout)

    def find_device(self, name):
        r = self.get("/api/tenant/devices", deviceName=name)
        if r.status_code == 200 and r.content:
            return r.json()
        return None

    def device_token(self, device_id):
        r = self.get(f"/api/device/{device_id}/credentials")
        r.raise_for_status()
        return r.json()["credentialsId"]
