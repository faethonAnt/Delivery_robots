import argparse

from tb_api import TB, settings

DEVICE_TYPE = "delivery-robot"      # device profile


def write_env(updates):
    lines, seen = [], set()
    if settings.ENV_FILE.exists():
        for line in settings.ENV_FILE.read_text().splitlines():
            key = line.split("=", 1)[0].strip()
            if key in updates:
                lines.append(f"{key}={updates[key]}")
                seen.add(key)
            else:
                lines.append(line)
    lines += [f"{k}={v}" for k, v in updates.items() if k not in seen]
    settings.ENV_FILE.write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="robot-01")
    args = ap.parse_args()

    tb = TB()
    device = tb.find_device(args.name)
    if device:
        print(f"device {args.name} already exists")
    else:
        r = tb.post("/api/device", {"name": args.name, "type": DEVICE_TYPE,
                                    "label": "Last-mile delivery robot"})
        if r.status_code != 200:
            raise SystemExit(f"Could not create device ({r.status_code}): {r.text[:200]}")
        device = r.json()
        print(f"created device {args.name} (profile '{DEVICE_TYPE}')")

    token = tb.device_token(device["id"]["id"])
    write_env({"TB_HOST": "localhost", "TB_PORT": "8883", "TB_TOKEN": token,
               "TB_CA": "thingsboard/certs/ca.pem", "TB_URL": tb.url,
               "TB_DEVICE": args.name})
    print(f"saved TB_TOKEN and connection settings to {settings.ENV_FILE}")


if __name__ == "__main__":
    main()
