import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ENV_FILE = ROOT / ".env"


def _load_env_file():
    values = {}
    if ENV_FILE.exists():
        for line in ENV_FILE.read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                values[k.strip()] = v.strip()
    return values


def get(name, default=None):
    return os.environ.get(name, _load_env_file().get(name, default))


def tb_mqtt():
    ca = get("TB_CA", "thingsboard/certs/ca.pem")
    if ca and not Path(ca).is_absolute():
        ca = str(ROOT / ca)
    return dict(host=get("TB_HOST", "localhost"),
                port=int(get("TB_PORT", "8883" if ca else "1883")),
                token=get("TB_TOKEN"),
                ca=ca or None)


def tb_rest():
    return dict(url=get("TB_URL", "http://localhost:8080").rstrip("/"),
                user=get("TB_USER", "tenant@thingsboard.org"),
                password=get("TB_PASSWORD", "tenant"))
