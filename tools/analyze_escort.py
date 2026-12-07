#!/usr/bin/env python3
"""Pass/fail analysis of a container run of the rover-escort scenario (scenario.type rover_escort; docs/EXPERIMENTS.md, "Rover escort").

    analyze_escort.py <log dir> <experiment_run.yaml>

Thresholds fixed in the docs before the first run, not tuned afterwards. Ground truth is the simulator's position as applied in ns-3
(ns3/pose_applied.csv, ENU metres, node = position in the agents list; the antenna offset, vertical in every config, is taken off z).

Every rover:
  1. armed in offboard mode, completed its leg and disarmed (<agent>_flight.log);
  2. ground truth ended within END_TOL_M of the planned end (spawn + drive.distance_m along drive.heading_deg) and never strayed more than
     LATERAL_TOL_M from the planned line;
  3. ground-truth z varied by at most Z_RANGE_M while driving (stayed on the road, did not flip).
Every drone (escorting rover R):
  4. reached its altitude and ended landed and disarmed (<agent>_flight.log);
  5. tracking, while R drives (from R first moving MOVE_M from its spawn to R reaching its end): horizontal distance between the drone and
     R + offset, median <= TRACK_MEDIAN_M and 95th percentile <= TRACK_P95_M (the follower lags its moving target, so these are not zero);
     height above its spawn point, median within ALT_TOL_M of altitude_m;
  6. the radio: R's messages kept arriving while R drove, with no gap over GAP_MAX_S (swarm_follower_<agent>.csv, receive times);
  7. it landed after R stopped broadcasting, not before (the landing follows the link loss the scenario causes on purpose).
Run validity as in tools/analyze_rover.py: ns-3 real-time lag within time.max_lag_ms; real-time factor (Isaac Sim: from the pose feed of the
first agent, tools/timehealth.py rtf_from_poses; Gazebo: bridge/rtf.csv) sliding mean >= time.min_rtf from the go signal to the last pose.
"""
import csv
import json
import math
import os
import statistics
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "orchestrator"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenario_escort
import vehicles
from timehealth import rtf_check, rtf_from_poses

END_TOL_M, LATERAL_TOL_M, Z_RANGE_M, MOVE_M = 2.0, 1.5, 0.35, 0.5
TRACK_MEDIAN_M, TRACK_P95_M, ALT_TOL_M, GAP_MAX_S = 2.5, 5.0, 1.0, 1.0

log, cfg_f = sys.argv[1:3]
cfg = yaml.safe_load(open(cfg_f))
s = scenario_escort.settings(cfg)
ok_all = True
report = {"settings": s, "agents": {}}


def check(name, cond, detail=""):
    global ok_all
    print(("PASS  " if cond else "FAIL  ") + name + (f"  ({detail})" if detail else ""))
    ok_all &= bool(cond)


def text(path):
    try:
        return open(path, errors="ignore").read()
    except FileNotFoundError:
        return ""


def rows(path):
    try:
        return list(csv.DictReader(open(path)))
    except FileNotFoundError:
        return []


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


go = f"{log}/go"
t_go = os.path.getmtime(go) if os.path.exists(go) else 0.0
poses = rows(f"{log}/ns3/pose_applied.csv")
idx = {a["name"]: i for i, a in enumerate(cfg["agents"])}
truth = {}                                                  # name -> [(t_wall, x, y, z_without_antenna)]
for a in cfg["agents"]:
    dz = float((a.get("antenna_offset") or [0, 0, 0])[2])
    truth[a["name"]] = [(float(r["t_wall_apply_s"]), float(r["x"]), float(r["y"]), float(r["z"]) - dz)
                        for r in poses if int(r["node"]) == idx[a["name"]] and float(r["t_wall_apply_s"]) >= t_go]

drive_window = {}                                           # rover name -> (t_start, t_end) wall time of its drive
for a in cfg["agents"]:
    if vehicles.kind(a) != "rover":
        continue
    name = a["name"]
    sx, sy = float(a["spawn_pose"][0]), float(a["spawn_pose"][1])
    h = math.radians(float(a["drive"]["heading_deg"]))
    dist = float(a["drive"]["distance_m"])
    ux, uy = math.cos(h), math.sin(h)
    ex, ey = sx + dist * ux, sy + dist * uy
    flight = text(f"{log}/{name}_flight.log")
    check(f"{name} (rover) armed in offboard mode", "Armed in offboard mode" in flight)
    check(f"{name} (rover) completed its leg and disarmed", "Route complete and disarmed" in flight)
    tr = truth[name]
    if not tr:
        check(f"{name} ground-truth poses present after the go signal", False)
        continue
    moving = [p for p in tr if math.hypot(p[1] - sx, p[2] - sy) > MOVE_M]
    t0 = moving[0][0] if moving else tr[0][0]
    arrived = [p for p in tr if p[0] >= t0 and math.hypot(p[1] - ex, p[2] - ey) <= END_TOL_M]
    t1 = arrived[0][0] if arrived else tr[-1][0]
    drive_window[name] = (t0, t1)
    end = math.hypot(tr[-1][1] - ex, tr[-1][2] - ey)
    lateral = max(abs(-(p[1] - sx) * uy + (p[2] - sy) * ux) for p in tr)
    zr = max(p[3] for p in tr) - min(p[3] for p in tr)
    check(f"{name} ended within {END_TOL_M} m of the planned end (ground truth)", end <= END_TOL_M, f"{end:.2f} m")
    check(f"{name} stayed within {LATERAL_TOL_M} m of the planned line (ground truth)", lateral <= LATERAL_TOL_M, f"worst {lateral:.2f} m")
    check(f"{name} ground-truth z varied by at most {Z_RANGE_M} m", zr <= Z_RANGE_M, f"{zr:.2f} m")
    report["agents"][name] = {"end_m": end, "lateral_max_m": lateral, "z_range_m": zr, "drive_s": t1 - t0}

for d, r, off in scenario_escort.pairs(cfg):
    name, rn = d["name"], r["name"]
    flight = text(f"{log}/{name}_flight.log")
    check(f"{name} (drone) reached its altitude", "Reached altitude" in flight)
    check(f"{name} (drone) landed and disarmed", "Landed and disarmed" in flight)
    td, trr = truth[name], truth[rn]
    if rn not in drive_window or not td or not trr:
        check(f"{name} ground truth for itself and {rn} present", False)
        continue
    t0, t1 = drive_window[rn]
    sz = float(d["spawn_pose"][2])
    # rover position at each drone sample: the rover sample nearest in time (both at the pose rate)
    j, errs, alts = 0, [], []
    for t, x, y, z in td:
        if not t0 <= t <= t1:
            continue
        while j + 1 < len(trr) and abs(trr[j + 1][0] - t) <= abs(trr[j][0] - t):
            j += 1
        errs.append(math.hypot(x - (trr[j][1] + off[0]), y - (trr[j][2] + off[1])))
        alts.append(z - sz)
    if not errs:
        check(f"{name} ground-truth samples while {rn} drove", False)
        continue
    med, p95, alt = statistics.median(errs), pct(errs, 0.95), statistics.median(alts)
    check(f"{name} tracked {rn} + offset: median horizontal error <= {TRACK_MEDIAN_M} m", med <= TRACK_MEDIAN_M, f"{med:.2f} m over {len(errs)} samples")
    check(f"{name} tracked {rn} + offset: 95th percentile <= {TRACK_P95_M} m", p95 <= TRACK_P95_M, f"{p95:.2f} m, max {max(errs):.2f} m")
    check(f"{name} median height above spawn within {ALT_TOL_M} m of {s['altitude_m']} m", abs(alt - float(s["altitude_m"])) <= ALT_TOL_M, f"{alt:.2f} m")
    # radio: receive times of R's messages (swarm_follower csv, wall clock in the agent container = host clock)
    rx = [float(q["t_rx_s"]) for q in rows(f"{log}/swarm_follower_{name}.csv")]
    inwin = [t for t in rx if t0 <= t <= t1]
    gap = max((b - a for a, b in zip([t0] + inwin, inwin + [t1])), default=float("inf"))
    check(f"{name} received {rn}'s state while it drove, no gap over {GAP_MAX_S} s", inwin and gap <= GAP_MAX_S,
          f"{len(inwin)} messages, longest gap {gap:.2f} s")
    # landing after the link loss: the drone's last airborne sample (more than 1 m above spawn) is after the rover's last message
    air = [t for t, x, y, z in td if z - sz > 1.0]
    last_rx = max(rx) if rx else None
    if air and last_rx:
        check(f"{name} landed after {rn} stopped broadcasting", air[-1] >= last_rx, f"last airborne {air[-1] - last_rx:+.1f} s from the last message")
    report["agents"][name] = {"track_median_m": med, "track_p95_m": p95, "track_max_m": max(errs), "alt_median_m": alt,
                              "rx_in_drive": len(inwin), "rx_longest_gap_s": gap}

# ---- run validity ----
try:
    summ = json.load(open(f"{log}/ns3/summary.json"))
    check("ns-3 real-time lag within limit", summ["valid_ns3_lag"], f"max {summ['ns3_max_lag_ms']} ms")
except FileNotFoundError:
    check("ns-3 summary.json written (clean shutdown)", False)
sim_type = cfg["simulator"]["type"]
rt = rtf_from_poses(poses, 0) if sim_type == "isaac" else [(float(r["t_wall_s"]), float(r["rtf"])) for r in rows(f"{log}/bridge/rtf.csv")]
sim_label = {"gazebo": "Gazebo", "isaac": "Isaac Sim (from the pose feed)"}.get(sim_type, sim_type)
if rt and poses:
    win, rmin = cfg["time"].get("rtf_window_s", 5.0), cfg["time"]["min_rtf"]
    t_end = max(float(r["t_wall_apply_s"]) for r in poses)
    rc = rtf_check(rt, max(t_go, float(poses[0]["t_wall_apply_s"]) + 5), t_end, rmin, win)
    check(f"{sim_label} RTF {win:g}-s sliding mean >= {rmin}", rc["ok"],
          f"worst window mean {rc['worst_window_mean']:.3f}, worst sample {rc['worst_sample']:.2f}" if rc["n"] else "no samples")
    report["rtf_worst_window_mean"] = rc["worst_window_mean"]
else:
    check(f"{sim_label} RTF samples present", False)

json.dump(report, open(f"{log}/escort_report.json", "w"), indent=1)
print("RESULT: " + ("PASS" if ok_all else "FAIL"))
