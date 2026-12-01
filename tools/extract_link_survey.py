#!/usr/bin/env python3
"""Extract a link survey (tools/linksurvey.py format) from a ROS 2 bag of a Wi-Fi walk.

  source /opt/ros/jazzy/setup.bash
  python3 tools/extract_link_survey.py <bag dir> [--node B] [--out logs/link_survey/<bag name>]

Derivations (ported from the dashboard's build_dash.py; all taken from the bag, nothing estimated):
- Position: /rtabmap/pose (map frame, metres), linearly interpolated to each sample time. 2-D only.
- Node position: cart pose when /marks received the label given by --node (operator parked beside the node).
  Every position is shifted so that node is the origin; distance is 2-D (antenna heights are not recorded).
- Polls: /net/radio_raw messages with kind == "poll"; RSSI is the `signal:` line of `iw station dump` (dBm, integer).
- Pings: /net/pings_raw. The logger writes an empty RTT when no reply has arrived by the next probe and writes the RTT if
  one arrives later, so a probe is lost only if no RTT was ever logged for its sequence number. Send time = log time - RTT
  for replies, log time - ping interval for losses. A ping's RSSI is the latest poll at or before its send time.
- Ping interval and payload come from /session/config. MAC addresses and counters are not kept.
Samples outside the pose time span are dropped (no position to interpolate).
"""
import argparse
import collections
import datetime
import hashlib
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import linksurvey as ls  # noqa: E402


def num(pat, s, cast=float):
    m = re.search(pat, s)
    return cast(m.group(1)) if m else None


def read_bag(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=["/rtabmap/pose", "/net/radio_raw", "/net/pings_raw", "/marks", "/session/config"]))
    D = collections.defaultdict(list)
    while r.has_next():
        t, d, ts = r.read_next()
        m = deserialize_message(d, get_message(types[t]))
        if t == "/rtabmap/pose":
            D[t].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.position.x, m.pose.position.y))
        else:
            D[t].append((ts / 1e9, m.data))
    return D


def build(D, node, bag_name, sha):
    pose = np.array(D["/rtabmap/pose"])
    T0 = float(pose[0, 0])

    def pos(t):
        return float(np.interp(t, pose[:, 0], pose[:, 1])), float(np.interp(t, pose[:, 0], pose[:, 2]))

    mark_t = next((t for t, s in D["/marks"] if s.strip() == node), None)
    if mark_t is None:
        raise SystemExit(f"no /marks message equal to {node!r} in the bag")
    BX, BY = pos(mark_t)

    def shifted(t):
        x, y = pos(t)
        x, y = x - BX, y - BY
        return round(x, 3), round(y, 3), round(float(np.hypot(x, y)), 2)

    inside = lambda t: pose[0, 0] <= t <= pose[-1, 0]  # noqa: E731
    track = [{"t_s": round(float(t - T0), 3), "x_m": round(float(x - BX), 3), "y_m": round(float(y - BY), 3)} for t, x, y in pose]

    polls = []
    for _, s in D["/net/radio_raw"]:
        j = json.loads(s)
        if j["kind"] != "poll" or not inside(float(j["t"])):
            continue
        iw, bato = j.get("iw", ""), j.get("bato", "")
        rssi = num(r"\n\tsignal:\s*(-?\d+)", iw, int)
        if rssi is None:
            continue
        x, y, d = shifted(float(j["t"]))
        polls.append({"t_s": round(float(j["t"]) - T0, 3), "x_m": x, "y_m": y, "dist_m": d, "rssi_dbm": float(rssi),
                      "tx_bitrate_mbps": num(r"tx bitrate:\s*([\d.]+)", iw), "rx_bitrate_mbps": num(r"rx bitrate:\s*([\d.]+)", iw),
                      "tx_mcs": num(r"tx bitrate:[^\n]*MCS (\d+)", iw, int),
                      "expected_tput_mbps": num(r"expected throughput:\s*([\d.]+)", iw),
                      "batman_tq": num(r"\*\s+\S+\s+[\d.]+s\s+\(\s*(\d+)\)", bato, int)})

    cfg = D["/session/config"][0][1]
    interval = num(r"interval_s\s*=\s*([\d.]+)", cfg)
    payload = num(r"size\s*=\s*(\d+)", cfg, int)
    if interval is None or payload is None:
        raise SystemExit("/session/config lacks interval_s or size")

    by = collections.defaultdict(list)
    for _, s in D["/net/pings_raw"]:
        j = json.loads(s)
        by[int(j["seq"])].append(j)
    pings = []
    for seq in sorted(by):
        recs = by[seq]
        ans = next((x for x in recs if x["rtt_ms"]), None)
        rtt = float(ans["rtt_ms"]) if ans else None
        t_send = float(ans["t"]) - rtt / 1000 if ans else float(recs[0]["t"]) - interval
        if not inside(t_send):
            continue
        x, y, d = shifted(t_send)
        pings.append({"seq": seq, "t_s": round(t_send - T0, 3), "x_m": x, "y_m": y, "dist_m": d, "lost": int(rtt is None),
                      "rtt_ms": rtt})
    ls.assign_rssi(pings, polls)
    for p in pings:
        p.setdefault("rssi_dbm", None)

    meta = {"kind": "measured", "source": bag_name, "source_sha256": sha,
            "start_local": datetime.datetime.fromtimestamp(T0).strftime("%Y-%m-%dT%H:%M:%S"),
            "duration_s": round(float(pose[-1, 0] - T0), 1), "ping_interval_s": interval, "ping_payload_b": payload,
            "node_b_marked_xy": [round(BX, 3), round(BY, 3)]}
    return {"track": track, "polls": polls, "pings": pings, "meta": meta}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--node", default="B", help="/marks label of the node the cart parked beside (the origin)")
    ap.add_argument("--out", help="default logs/link_survey/<bag name>")
    a = ap.parse_args()
    bag = a.bag.rstrip("/")
    name = os.path.basename(bag)
    out = a.out or os.path.join("logs", "link_survey", name)
    mcaps = sorted(f for f in os.listdir(bag) if f.endswith(".mcap"))
    if len(mcaps) != 1:
        raise SystemExit(f"expected exactly one .mcap in {bag}, found {len(mcaps)}")
    h = hashlib.sha256()
    with open(os.path.join(bag, mcaps[0]), "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    sv = build(read_bag(bag), a.node, name, h.hexdigest())
    ls.write_survey(out, sv)
    lost = sum(p["lost"] for p in sv["pings"])
    print(f"{len(sv['polls'])} polls, {len(sv['pings'])} pings, {lost} lost; node {a.node} marked at {sv['meta']['node_b_marked_xy']}")
    print(f"sha256 {sv['meta']['source_sha256']}  duration {sv['meta']['duration_s']} s  -> {out}")
    f = ls.fit_log_distance(sv["polls"])
    print(f"whole-run fit: a = {f['a_dbm']:.1f} dBm, n = {f['n']:.2f}, sigma = {f['sigma_db']:.1f} dB, count {f['count']}")


if __name__ == "__main__":
    main()
