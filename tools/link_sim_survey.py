#!/usr/bin/env python3
"""Convert one simulated run into a survey directory (tools/linksurvey.py format), so it is scored like the measured walk.

    link_sim_survey.py RUN_DIR --ns3-log DIR --rx-node ID --out DIR [--ping-interval 0.2] [--ping-payload 56]

RUN_DIR holds replay_log.csv (tools/replay_pose_feed.py) and ping.txt (`ping -D -O` output from the mover); DIR holds the
ns-3 scenario's rssi.csv and lag.csv. Wall time (unix) is mapped to track time through replay_log.csv. Only the playing
window is kept: it starts at the first row where t_track increases (the hold is dropped) and ends at the last row; survey
t_s = track time - window start. Polls: one per whole track second, the last rssi.csv row of --rx-node (ns-3 node id,
agent1 = 0) at or before that instant. Pings: send time mapped to track time, position interpolated from the replay log
(node B at the origin), RSSI from the poll samples via assign_rssi (as for the measured survey).
Modelling note: the RSSI is what the ns-3 receiver reported for frames to rx_node, i.e. its own loss chain.
"""
import argparse
import csv
import json
import math
import os

import numpy as np

import linksurvey as ls


def _rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def convert(run_dir, ns3_dir, rx_node, interval_s=0.2, payload_b=56):
    rl = _rows(os.path.join(run_dir, "replay_log.csv"))
    tw = np.array([float(r["t_wall"]) for r in rl])
    tt = np.array([float(r["t_track"]) for r in rl])
    xs = np.array([float(r["x_m"]) for r in rl])
    ys = np.array([float(r["y_m"]) for r in rl])
    inc = np.nonzero(np.diff(tt) > 0)[0]
    if len(inc) == 0:
        raise SystemExit("replay_log.csv: t_track never increases (no playing window)")
    i0 = int(inc[0]) + 1
    tw, tt, xs, ys = tw[i0:], tt[i0:], xs[i0:], ys[i0:]
    t0, t1 = float(tt[0]), float(tt[-1])

    def pos(track_t):
        return float(np.interp(track_t, tt, xs)), float(np.interp(track_t, tt, ys))

    track = [{"t_s": float(t - t0), "x_m": float(x), "y_m": float(y)} for t, x, y in zip(tt, xs, ys)]
    track = track[::5] + ([track[-1]] if (len(track) - 1) % 5 else [])

    rssi = [(float(r["t_wall_s"]), float(r["signal_dbm"])) for r in _rows(os.path.join(ns3_dir, "rssi.csv"))
            if int(r["rx_node"]) == rx_node]
    rssi.sort()
    rw = [a for a, _ in rssi]
    from bisect import bisect_right
    polls = []
    for k in range(math.ceil(t0), math.floor(t1) + 1):
        wall = float(np.interp(k, tt, tw))
        j = bisect_right(rw, wall) - 1
        if j < 0:
            continue
        x, y = pos(k)
        polls.append({"t_s": float(k - t0), "x_m": x, "y_m": y, "dist_m": math.hypot(x, y), "rssi_dbm": rssi[j][1]})

    with open(os.path.join(run_dir, "ping.txt")) as f:
        raw = ls.parse_ping_log(f.read().splitlines(), interval_s)
    pings = []
    for p in raw:
        w = p["t_send_unix"]
        if w < tw[0] or w > tw[-1]:
            continue
        t = float(np.interp(w, tw, tt))
        x, y = pos(t)
        pings.append({"seq": p["seq"], "t_s": t - t0, "x_m": x, "y_m": y, "dist_m": math.hypot(x, y),
                      "lost": p["lost"], "rtt_ms": p["rtt_ms"], "rssi_dbm": None})
    ls.assign_rssi(pings, polls)

    lags = [float(r["lag_ms"]) for r in _rows(os.path.join(ns3_dir, "lag.csv"))]
    meta = {"kind": "simulated", "source": os.path.abspath(run_dir), "source_sha256": None, "start_local": "",
            "duration_s": t1 - t0, "ping_interval_s": interval_s, "ping_payload_b": payload_b, "node_b_marked_xy": None,
            "max_lag_ms": max(lags) if lags else None}
    return {"track": track, "polls": polls, "pings": pings, "meta": meta}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--ns3-log", required=True)
    ap.add_argument("--rx-node", type=int, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--ping-interval", type=float, default=0.2)
    ap.add_argument("--ping-payload", type=int, default=56)
    a = ap.parse_args()
    sv = convert(a.run_dir, a.ns3_log, a.rx_node, a.ping_interval, a.ping_payload)
    ls.write_survey(a.out, sv)
    lost = sum(p["lost"] for p in sv["pings"])
    print(f"{a.out}: {len(sv['polls'])} polls, {len(sv['pings'])} pings ({lost} lost), duration {sv['meta']['duration_s']:.2f} s, "
          f"max ns-3 lag {sv['meta']['max_lag_ms']} ms")


if __name__ == "__main__":
    main()
