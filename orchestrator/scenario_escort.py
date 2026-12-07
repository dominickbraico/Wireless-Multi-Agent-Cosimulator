#!/usr/bin/env python3
"""The rover-escort scenario, as run by one agent container after PX4 is ready (called from agent_main.py).

Selected by `scenario.type: rover_escort`. Leader-follower with several leaders: every rover is a leader and drives one straight leg; every
multirotor escorts one rover, named by its `escort:` key, flying at `scenario.rover_escort.altitude_m` and keeping the horizontal offset it
spawned at (or `follower_offset`). The only traffic on the radio is each rover's LeaderState, as in the leader-follower scenario; a drone's
swarm node keeps only its own rover's (swarm_node `leader_id` = the rover's px4_instance + 1).

  rover   swarm node (leader) at once; after /logs/go waits `start_delay_s` (the drones take off meanwhile), then drives its leg
          (`drive: {heading_deg, distance_m}` on the agent; heading ENU degrees, 0 = East) at `speed_mps` and disarms; `stop_after_s` later
          it stops its swarm node, so its drone sees the link go and lands
  drone   swarm node (follower of its rover); after /logs/go takes off and follows (follower_flight, lands when the link is lost)

Files in /logs: <agent>_flight.log, swarm_<agent>.log, swarm_follower_<agent>.csv (drones), rover/rover_<agent>.csv (rovers), <agent>.done.
Checked by tools/analyze_escort.py; see docs/EXPERIMENTS.md, "Rover escort".
"""
import os
import time

import fleet
import supervise
import vehicles
from supervise import file_contains, spawn, wait_for

DEFAULTS = {"speed_mps": 1.5, "altitude_m": 8.0, "acceptance_radius_m": 1.0, "start_delay_s": 20.0, "stop_after_s": 3.0,
            "link_timeout_s": 2.5}


def settings(cfg):
    given = ((cfg.get("scenario") or {}).get("rover_escort")) or {}
    unknown = set(given) - set(DEFAULTS)
    if unknown:
        raise SystemExit(f"scenario.rover_escort: unknown keys {sorted(unknown)} (known: {sorted(DEFAULTS)})")
    return {**DEFAULTS, **given}


def pairs(cfg):
    """-> [(drone_agent, rover_agent, [ox, oy, oz])]; raises SystemExit if the fleet does not fit the scenario."""
    by_name = {a["name"]: a for a in cfg["agents"]}
    out, escorted = [], set()
    for a in cfg["agents"]:
        kind = vehicles.kind(a)
        if kind == "rover":
            d = a.get("drive") or {}
            if "heading_deg" not in d or "distance_m" not in d:
                raise SystemExit(f"rover_escort: rover {a['name']} needs drive: {{heading_deg, distance_m}}")
        elif kind == "multirotor":
            r = by_name.get(a.get("escort"))
            if r is None or vehicles.kind(r) != "rover":
                raise SystemExit(f"rover_escort: multirotor {a['name']} needs escort: <name of a rover agent>, got {a.get('escort')!r}")
            if r["name"] in escorted:
                raise SystemExit(f"rover_escort: rover {r['name']} has more than one escort")
            escorted.add(r["name"])
            off = ([float(v) for v in a["follower_offset"]] if a.get("follower_offset") is not None else
                   [float(a["spawn_pose"][0]) - float(r["spawn_pose"][0]), float(a["spawn_pose"][1]) - float(r["spawn_pose"][1]), 0.0])
            out.append((a, r, off))
        else:
            raise SystemExit(f"rover_escort: agent {a['name']} is a {kind}; only rovers and multirotors take part")
    return out


def run(cfg, agent, name, inst, logs, dds):
    s = settings(cfg)
    escort = {d["name"]: (r, off) for d, r, off in pairs(cfg)}
    is_rover = vehicles.kind(agent) == "rover"
    sx, sy = float(agent["spawn_pose"][0]), float(agent["spawn_pose"][1])

    senv = dict(os.environ, SWARM_MODE="px4", CYCLONEDDS_URI=f"file://{dds}/cyclonedds_agent.xml")
    sargs = ["ros2", "run", "swarm_control", "swarm_node", "--ros-args", "-p", f"role:={'leader' if is_rover else 'follower'}",
             "-p", f"agent_id:={inst + 1}", "-p", f"px4_instance:={inst}", "-p", f"spawn_xy:=[{sx},{sy}]"] + fleet.qos_args(cfg)
    if is_rover:
        sargs += ["-p", "rate_hz:=10.0"]
    else:
        rover, off = escort[name]
        sargs += ["-p", f"leader_id:={int(rover['px4_instance']) + 1}", "-p", f"offset:=[{off[0]},{off[1]},{off[2]}]",
                  "-p", f"log_csv:={logs}/swarm_follower_{name}.csv"]
    swarm = spawn(sargs, f"{logs}/swarm_{name}.log", env=senv, label="swarm")

    if not wait_for(lambda: os.path.exists(f"{logs}/go") or supervise.died(), 900):
        print(f"agent_main[{name}]: no go signal within 900 s", flush=True)
        supervise.stop_all()

    lenv = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="0")
    flight_log = f"{logs}/{name}_flight.log"
    if is_rover:
        time.sleep(float(s["start_delay_s"]))
        d = agent["drive"]
        fargs = ["ros2", "run", "px4_offboard_control", "rover_line", "--ros-args", "-p", f"px4_instance:={inst}",
                 "-p", f"heading_deg:={float(d['heading_deg'])}", "-p", f"distance:={float(d['distance_m'])}",
                 "-p", f"speed:={float(s['speed_mps'])}", "-p", f"acceptance_radius:={float(s['acceptance_radius_m'])}",
                 "-p", f"log_csv:={logs}/rover/rover_{name}.csv"]
        spawn(fargs, flight_log, env=lenv, label="flight")
        done = lambda: file_contains(flight_log, "Route complete and disarmed")
        wait_for(done, 120 + float(d["distance_m"]) / float(s["speed_mps"]) * 2)
        time.sleep(float(s["stop_after_s"]))
        supervise.kill_group(swarm)                     # the link goes away: this rover's drone must now detect it and land
        print(f"agent_main[{name}]: route complete={done()}; swarm node stopped", flush=True)
    else:
        fargs = ["ros2", "run", "px4_offboard_control", "follower_flight", "--ros-args", "-p", f"px4_instance:={inst}",
                 "-p", f"altitude:={float(s['altitude_m'])}", "-p", f"spawn_xy:=[{sx},{sy}]", "-p", "on_link_lost:=land",
                 "-p", f"link_timeout_s:={float(s['link_timeout_s'])}"]
        spawn(fargs, flight_log, env=lenv, label="flight")
        landed = lambda: file_contains(flight_log, "Landed and disarmed")
        wait_for(landed, 600)
        print(f"agent_main[{name}]: landed={landed()}", flush=True)
    open(f"{logs}/{name}.done", "w").close()
    while True:
        time.sleep(60)
