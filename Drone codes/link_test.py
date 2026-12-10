#!/usr/bin/env python3
"""
UDP link test for the three-drone triangle (no ROS, no PX4, nothing flies).

Run one copy on each Pi (all three at the same time):
    DRONE0_IP=192.168.1.10 DRONE1_IP=192.168.1.11 DRONE2_IP=192.168.1.12 python3 link_test.py --id 0
    (same IPs, with --id 1 on the second Pi and --id 2 on the third)

It uses the same ports as the flight script (BASE_PORT + id), so do NOT run it at the same time as
three_drone_triangle_real.py on the same Pi.

Every second it prints, for each other drone:
    rx/s   packets received in the last second (should be about 10)
    loss%  packets missed since the start, counted from sequence numbers
    gap    longest silence in the last second (the flight script treats > 0.5 s as "stale")
    stale  how many times a silence longer than 0.5 s happened since the start
Leave it running for a few minutes, and walk the drones around to the spots where you will fly.
"""

import argparse
import json
import os
import socket
import threading
import time

BASE_PORT = 14800
DRONE_IDS = (0, 1, 2)
SEND_HZ = 10.0
STALE_SEC = 0.5   # same as NEIGHBOR_TIMEOUT_SEC in the flight script


class Stats:
    def __init__(self):
        self.total = 0
        self.lost = 0
        self.last_seq = None
        self.last_time = None
        self.stale_events = 0
        self.win_rx = 0
        self.win_max_gap = 0.0


def main():
    ap = argparse.ArgumentParser(description="UDP link test between the three drones")
    ap.add_argument("--id", type=int, required=True, choices=DRONE_IDS)
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = until Ctrl+C)")
    args = ap.parse_args()

    ips = {i: os.environ.get(f"DRONE{i}_IP") for i in DRONE_IDS}
    missing = [i for i in DRONE_IDS if not ips[i]]
    if missing:
        raise SystemExit(f"Set DRONE{missing[0]}_IP (and the other DRONE<N>_IP variables) before running.")
    peers = [p for p in DRONE_IDS if p != args.id]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", BASE_PORT + args.id))
    sock.settimeout(0.2)

    stats = {p: Stats() for p in peers}
    lock = threading.Lock()
    running = True

    def rx_loop():
        while running:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return
            now = time.monotonic()
            try:
                pkt = json.loads(data.decode())
                pid, seq = int(pkt["id"]), int(pkt["seq"])
            except (ValueError, KeyError, TypeError, UnicodeDecodeError):
                continue
            if pid not in stats:
                continue
            with lock:
                s = stats[pid]
                if s.last_time is not None:
                    gap = now - s.last_time
                    s.win_max_gap = max(s.win_max_gap, gap)
                    if gap > STALE_SEC:
                        s.stale_events += 1
                if s.last_seq is not None:
                    if seq > s.last_seq + 1:
                        s.lost += seq - s.last_seq - 1
                    elif seq <= s.last_seq:      # the other script was restarted
                        s.total = s.lost = 0
                s.last_seq, s.last_time = seq, now
                s.total += 1
                s.win_rx += 1

    threading.Thread(target=rx_loop, daemon=True).start()

    print(f"Drone {args.id} listening on UDP {BASE_PORT + args.id}, sending to "
          + ", ".join(f"drone {p} at {ips[p]}:{BASE_PORT + p}" for p in peers))
    seq = 0
    t0 = time.monotonic()
    next_send = t0
    next_print = t0 + 1.0
    try:
        while True:
            now = time.monotonic()
            if args.duration and now - t0 >= args.duration:
                break
            if now >= next_send:
                seq += 1
                data = json.dumps({"id": args.id, "seq": seq, "t": time.time()}).encode()
                for p in peers:
                    try:
                        sock.sendto(data, (ips[p], BASE_PORT + p))
                    except OSError as e:
                        print(f"send to drone {p} failed: {e}")
                next_send += 1.0 / SEND_HZ
            if now >= next_print:
                next_print += 1.0
                parts = []
                with lock:
                    for p in peers:
                        s = stats[p]
                        if s.last_time is None:
                            parts.append(f"drone {p}: NO DATA YET")
                            continue
                        silent = now - s.last_time
                        max_gap = max(s.win_max_gap, silent)
                        seen = s.total + s.lost
                        loss = 100.0 * s.lost / seen if seen else 0.0
                        flag = "OK " if s.win_rx >= 7 and max_gap <= STALE_SEC else "BAD"
                        parts.append(f"drone {p}: {flag} rx/s={s.win_rx:2d} loss={loss:4.1f}% "
                                     f"gap={max_gap:.2f}s stale={s.stale_events}")
                        s.win_rx, s.win_max_gap = 0, 0.0
                print(f"[{now - t0:6.1f}s] " + " | ".join(parts))
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        sock.close()
    print("Done.")


if __name__ == "__main__":
    main()
