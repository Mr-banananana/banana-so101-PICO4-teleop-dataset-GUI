"""Find the phone running LensCast on the LAN and print its stream URL.

DHCP reassigns the phone IP, which breaks every hardcoded URL. Run this to
discover the current address. Two methods, in order:
  1. Ask ADB for the device IP (works if USB / wireless ADB is connected).
  2. Scan the local /24 subnet for :8080/api/status with a LensCast signature.

Usage:
  python -m scripts.find_phone
  python -m scripts.find_phone --subnet 192.168.1 --workers 32
"""
import argparse
import concurrent.futures
import json
import subprocess
import urllib.request

TIMEOUT = 0.6


def via_adb():
    try:
        out = subprocess.run(["adb", "shell", "ip", "-4", "addr", "show", "wlan0"],
                             capture_output=True, text=True, timeout=4).stdout
        import re
        m = re.search(r"inet (\d+\.\d+\.\d+\.\d+)/", out)
        return m.group(1) if m else None
    except Exception:
        return None


def probe(ip):
    url = f"http://{ip}:8080/api/status"
    try:
        with urllib.request.urlopen(url, timeout=TIMEOUT) as r:
            data = json.loads(r.read(4096))
        if "streaming" in data and "camera" in data:
            active = data["streaming"].get("isActive")
            return ip, active
    except Exception:
        return None
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--subnet", help="first 3 octets, e.g. 192.168.1 (auto from PC if omitted)")
    ap.add_argument("--workers", type=int, default=48)
    args = ap.parse_args()

    subnet = args.subnet
    if not subnet:
        adb_ip = via_adb()
        if adb_ip:
            subnet = ".".join(adb_ip.split(".")[:3])
            print(f"[find] subnet from ADB: {subnet}")
        else:
            import socket
            local = socket.gethostbyname(socket.gethostname())
            subnet = ".".join(local.split(".")[:3])
            print(f"[find] subnet from PC: {subnet} (local={local})")

    found = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as ex:
        for result in ex.map(probe, (f"{subnet}.{i}" for i in range(1, 255))):
            if result:
                found.append(result)

    if not found:
        print("[find] no LensCast found. Is the phone on WiFi with the app streaming?")
        return 1
    for ip, active in found:
        print(f"[find] LensCast @ {ip}  stream_active={active}")
        print(f"       URL: http://{ip}:8080/stream")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
