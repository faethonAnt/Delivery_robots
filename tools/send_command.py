import argparse
import time

from tb_api import TB, settings


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("method", choices=["pause", "resume", "return_to_hub"])
    ap.add_argument("--device", default=settings.get("TB_DEVICE", "robot-01"))
    args = ap.parse_args()

    tb = TB()
    device = tb.find_device(args.device)
    if not device:
        raise SystemExit(f"device {args.device} not found (run tools/tb_setup.py)")
    t0 = time.perf_counter()
    # two-way RPC
    r = tb.post(f"/api/plugins/rpc/twoway/{device['id']['id']}",
                {"method": args.method, "params": {}, "timeout": 5000}, timeout=10)
    ms = (time.perf_counter() - t0) * 1000
    if r.status_code == 200:
        print(f"robot replied {r.json()} in {ms:.0f} ms")
    elif r.status_code in (408, 504):
        print("no reply: is the robot running with --tb?")
    else:
        print(f"error {r.status_code}: {r.text[:200]}")


if __name__ == "__main__":
    main()
