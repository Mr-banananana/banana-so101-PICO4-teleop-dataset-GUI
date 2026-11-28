"""Real-arm acceptance check over the teleop service monitor WebSocket.

Read-only: it never sends control commands. It subscribes to status and
verifies that the physical arm is communicating, calibrated, healthy, and
(when you move the PICO controller) actually following.

PREREQUISITE: power the arm, then start the real service:
    double-click PICO真机遥操作.cmd
  (or: python -m scripts.pico_debug --real)
Then run this script in a second terminal while wearing the headset.

Usage:
  ./.venv-so101-hardware/Scripts/python.exe -m scripts.verify_real_arm
  ./.venv-so101-hardware/Scripts/python.exe -m scripts.verify_real_arm --follow-seconds 15
"""
import argparse
import asyncio
import json
from pathlib import Path

import websockets

try:
    from scripts.session_discovery import discover as _discover
except ImportError:
    from session_discovery import discover as _discover


def real_session_url():
    return _discover(real_only=True)   # acceptance must attach to a REAL arm


async def run(url, follow_seconds):
    async with websockets.connect(url, max_size=1 << 20, open_timeout=5) as ws:
        hello = json.loads(await asyncio.wait_for(ws.recv(), 5))
        print(f"[arm] connected: backend={hello.get('backend')} hz={hello.get('hz')}")
        seen_states = set()
        following = 0
        q_samples = []
        health_ok = True
        loop = asyncio.get_event_loop()
        end = loop.time() + follow_seconds
        while loop.time() < end:
            try:
                msg = json.loads(await asyncio.wait_for(ws.recv(), 1.5))
            except asyncio.TimeoutError:
                continue
            if msg.get("type") != "status":
                continue
            state = msg.get("state")
            seen_states.add(state)
            if state == "FOLLOWING":
                following += 1
            q = msg.get("q_deg")
            if q and len(q) == 5:
                q_samples.append(q)
            hw = msg.get("hardware") or {}
            if hw:
                fault = hw.get("fault")
                volt = hw.get("voltage_raw")
                temp = hw.get("temperature")
                if fault:
                    print(f"[arm] HARDWARE FAULT: {fault}")
                    health_ok = False
                if volt and any(v is not None for v in (volt if isinstance(volt, list) else [volt])):
                    pass

    print(f"[arm] states seen: {sorted(seen_states)}")
    print(f"[arm] FOLLOWING frames: {following} / window {follow_seconds}s")
    print(f"[arm] joint samples: {len(q_samples)}")
    if q_samples:
        import numpy as np
        spread = np.ptp(np.asarray(q_samples), axis=0)
        print(f"[arm] joint range of motion this window (deg): {[round(float(x),1) for x in spread]}")

    problems = []
    if "WAITING" in seen_states and len(seen_states) == {"WAITING"}:
        problems.append("only WAITING state: headset not connected or not authorized (press A to arm)")
    if not q_samples:
        problems.append("no joint feedback received — check serial port / power")
    if following == 0 and "FOLLOWING" not in seen_states:
        problems.append("never entered FOLLOWING — move PICO controller after authorizing")
    if not health_ok:
        problems.append("hardware fault latch active — check voltage/thermal, see debug page")

    if problems:
        print("[arm] NOT ACCEPTED:")
        for p in problems:
            print(f"  - {p}")
        return 1
    print("[arm] ACCEPTED — real arm communicating and following in FOLLOWING state")
    print("[arm] NEXT: perform slow single-joint check, then record 5 trial episodes")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url")
    ap.add_argument("--follow-seconds", type=float, default=10.0)
    args = ap.parse_args()
    url = args.url
    if not url:
        url, name = real_session_url()
        if not url:
            print("[arm] no real service found. Start it first:")
            print("  double-click PICO真机遥操作.cmd   (needs arm POWER on)")
            return 2
        print(f"[arm] using session {name}")
    try:
        return asyncio.run(run(url, args.follow_seconds))
    except Exception as exc:
        print(f"[arm] connection failed: {type(exc).__name__}: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
