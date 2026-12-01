#!/usr/bin/env python3
"""Replay a recorded track into the ns-3 pose port (stand-in for adapters/gazebo/pose_bridge.py).

Stdlib only: it runs inside the ns-3 container, which has python3 but no numpy/yaml.
Track file: CSV `t_s,x_m,y_m` (node B at the origin, see tools/linksurvey.py survey format).
The mover follows the track (linear interpolation, constant `--height`); the fixed node sits at (0, 0, height).
Sends for `--hold` s the position at `--from`, then plays `--from`..`--to` in real time, then exits.
The wire format is copied from pose_bridge.encode(); t_sim is track time. Ticks are scheduled from a
monotonic start so sleep jitter never accumulates as drift.

    replay_pose_feed.py --track track.csv --addr IP --port N [--rate 50] [--from S] [--to S] [--hold S]
                        [--height 1.0] [--mover agent1] [--fixed agent2] [--log replay_log.csv]
"""
import argparse
import bisect
import csv
import json
import socket
import time


def encode(seq, t_sim, agents):
    return json.dumps({"seq": seq, "t_sim": round(t_sim, 6), "t_wall": round(time.time(), 6),
                       "agents": agents}, separators=(",", ":")).encode()


def load_track(path):
    with open(path) as f:
        rows = sorted((float(r["t_s"]), float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{path}: empty track")
    return [r[0] for r in rows], [r[1] for r in rows], [r[2] for r in rows]


def position(track, t):
    ts, xs, ys = track
    if t <= ts[0]:
        return xs[0], ys[0]
    if t >= ts[-1]:
        return xs[-1], ys[-1]
    i = bisect.bisect_right(ts, t)
    f = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return xs[i - 1] + f * (xs[i] - xs[i - 1]), ys[i - 1] + f * (ys[i] - ys[i - 1])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--track", required=True)
    ap.add_argument("--addr", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--rate", type=float, default=50.0, help="datagrams per second")
    ap.add_argument("--from", dest="t0", type=float, default=0.0, help="track time to start at, s")
    ap.add_argument("--to", dest="t1", type=float, default=None, help="track time to stop at, s (default: end of track)")
    ap.add_argument("--hold", type=float, default=0.0, help="seconds to sit at the --from position first")
    ap.add_argument("--height", type=float, default=1.0)
    ap.add_argument("--mover", default="agent1")
    ap.add_argument("--fixed", default="agent2")
    ap.add_argument("--log", default="replay_log.csv")
    a = ap.parse_args()
    track = load_track(a.track)
    t1 = track[0][-1] if a.t1 is None else a.t1
    if t1 < a.t0:
        raise SystemExit("--to must not be before --from")
    period = 1.0 / a.rate
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (a.addr, a.port)
    start = time.monotonic()
    n = 0
    with open(a.log, "w", buffering=1) as log:
        log.write("t_wall,t_track,x_m,y_m\n")
        while True:
            el = n * period
            t_track = a.t0 if el < a.hold else a.t0 + (el - a.hold)
            if t_track > t1 + 1e-9:
                break
            x, y = position(track, t_track)
            agents = {a.mover: [round(x, 4), round(y, 4), a.height], a.fixed: [0, 0, a.height]}
            delay = start + el - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            sock.sendto(encode(n, t_track, agents), dest)
            log.write(f"{time.time():.6f},{t_track:.6f},{x:.4f},{y:.4f}\n")
            n += 1


if __name__ == "__main__":
    main()
