"""Probe the PICO teleop service over a monitor WebSocket and report the fields
needed for ACT recording (q_deg / gripper / command / state).

No robot motion, no serial, no camera. Run in a second terminal while a
pico_teleop service is up. It finds the session metadata written by the service
and subscribes read-only as a monitor peer.

Usage:
    python -m scripts.pico_probe_status                 # auto-detect session
    python -m scripts.pico_probe_status --seconds 5 --max-print 5
    python -m scripts.pico_probe_status --url ws://localhost:8443/ws?token=...&role=monitor
"""
import argparse
import asyncio
import json
import time
from pathlib import Path

from mujoco_pick_place.so101.kinematics import ROOT

import websockets


REQUIRED = ("q_deg", "gripper", "command", "state")


def url_from_session():
    out = ROOT / "artifacts/pico-teleop"
    candidates = [out / "real-session.json", out / "virtual-session.json", out / "session.json"]
    for path in candidates:
        if not path.is_file():
            continue
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            continue
        desktop = data.get("desktop_url", "")
        if not desktop.startswith("http://localhost:"):
            continue
        # desktop_url = http://localhost:PORT/?token=...&role=monitor
        host_port = desktop.split("/")[2]
        query = desktop.split("?", 1)[1] if "?" in desktop else ""
        return f"ws://{host_port}/ws?{query}", path.name
    return None, None


async def probe(url, seconds, max_print):
    started = time.monotonic()
    total = 0
    printed = 0
    first = None
    async with websockets.connect(url, max_size=1 << 20, open_timeout=5) as ws:
        hello = json.loads(await asyncio.wait_for(ws.recv(), 5))
        print(f"[probe] connected: role={hello.get('role')} hz={hello.get('hz')} backend={hello.get('backend')}")
        while time.monotonic() - started < seconds:
            try:
                raw = await asyncio.wait_for(ws.recv(), 2)
            except asyncio.TimeoutError:
                print("[probe] no status for 2s — is the service ticking?")
                continue
            msg = json.loads(raw)
            if msg.get("type") != "status":
                continue
            total += 1
            if first is None:
                first = msg
            if printed < max_print:
                missing = [k for k in REQUIRED if k not in msg]
                q = msg.get("q_deg")
                cmd = msg.get("command")
                print(
                    f"[probe] state={msg.get('state')} q_deg={None if q is None else [round(float(x), 2) for x in q]} "
                    f"gripper={msg.get('gripper')} command={None if cmd is None else [round(float(x), 2) for x in cmd]} "
                    f"missing={missing}"
                )
                printed += 1
    elapsed = time.monotonic() - started
    print(f"[probe] received {total} status in {elapsed:.2f}s (~{total / elapsed:.1f} Hz)")
    ok = first is not None and all(k in first for k in REQUIRED)
    print("[probe] RESULT: " + ("PASS — all ACT fields present" if ok else "FAIL — missing fields, stop here"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--url", help="explicit monitor ws url; overrides session autodetect")
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--max-print", type=int, default=5)
    args = ap.parse_args()
    url = args.url
    if not url:
        url, name = url_from_session()
        if not url:
            print("[probe] no session metadata found. Start the service first:")
            print("  python -m scripts.pico_teleop --virtual-hardware --no-log")
            return 2
        print(f"[probe] using session {name}")
    try:
        return asyncio.run(probe(url, args.seconds, args.max_print))
    except (OSError, ValueError, websockets.exceptions.WebSocketException) as exc:
        print(f"[probe] connection failed: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
